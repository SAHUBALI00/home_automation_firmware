/*
 * Smart Home Automation with Voice Control - ESP32 firmware
 *
 * Android app -> MQTT broker -> this ESP32 -> 4-channel relay module.
 * The ESP32 publishes back both the COMMANDED state (what the GPIO is set to)
 * and the MEASURED state (what the ACS712 current sensor actually sees).
 * Those two are never merged: a disagreement between them is the fault signal.
 *
 * Board: ESP32-WROOM-32 DevKit V1
 */

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

// ============================================================================
//  USER CONFIG - edit these
// ============================================================================
// Wi-Fi credentials live in include/secrets.h (git-ignored).
// Copy include/secrets.example.h to include/secrets.h and fill it in.
#include "secrets.h"
static const char* WIFI_SSID = SECRET_WIFI_SSID;
static const char* WIFI_PASS = SECRET_WIFI_PASS;

// All three topics are derived from this one prefix.
#define TOPIC_PREFIX "home/tushar-bpit-xxaa"
// ============================================================================

static const char*    MQTT_BROKER = "test.mosquitto.org";
static const uint16_t MQTT_PORT   = 1883;

static const char* TOPIC_CMD    = TOPIC_PREFIX "/cmd";
static const char* TOPIC_STATE  = TOPIC_PREFIX "/state";
static const char* TOPIC_STATUS = TOPIC_PREFIX "/status";

// ---------------------------------------------------------------------------
//  Pins
// ---------------------------------------------------------------------------
const int NUM_CH = 4;
const int CH_PIN[NUM_CH]    = { 16, 17, 18, 19 };
// -1 = no sensor fitted. Sensor pins must be ADC1 (GPIO 32-39): ADC2 is
// unusable while Wi-Fi is active.
const int CH_SENSOR[NUM_CH] = { 34, -1, -1, -1 };

const int PIN_BUTTON = 23;   // master all-off, to GND
const int PIN_LED    = 2;    // on-board, solid = MQTT connected

// Relay module is active LOW.
const int RELAY_ON  = LOW;
const int RELAY_OFF = HIGH;

// ---------------------------------------------------------------------------
//  Current sensing (ACS712-05B) - values characterised on this hardware
// ---------------------------------------------------------------------------
const float MV_PER_AMP = 185.0f;

const float ZERO_MIN_MV   = 2200.0f;  // startup zero must land in here
const float ZERO_MAX_MV   = 2800.0f;
const float HEALTH_MIN_MV = 2000.0f;  // any reading outside = sensor dead/unplugged
const float HEALTH_MAX_MV = 3000.0f;

// Magnitude test mode (USE_ABS_DELTA): load reads ~|90| mV, energised relay with
// no load reads ~|22| mV, so the clear level must sit above 22 or a
// disconnected load would never drop out of "flowing".
const float ON_THRESHOLD_MV  = 60.0f; // |delta| to assert "current flowing"
const float OFF_THRESHOLD_MV = 50.0f; // |delta| to clear it (hysteresis)
const uint8_t CONFIRM_READINGS = 3;   // consecutive readings before flow flips

const int SAMPLES_READING  = 400;
const int SAMPLES_ZERO     = 1000;
const int SAMPLE_GAP_US    = 200;

// 1 = print raw reading / zero / signed delta once a second per sensed channel.
#define SENSOR_DEBUG 1

// 1 = compare abs(delta) against the thresholds (test mode); 0 = signed (spec).
#define USE_ABS_DELTA 1

// flow[] values in the published state
const int FLOW_ON        = 1;
const int FLOW_OFF       = 0;
const int FLOW_NO_SENSOR = -1;
const int FLOW_BAD       = -2;

// ---------------------------------------------------------------------------
//  Timing
// ---------------------------------------------------------------------------
const unsigned long SETTLE_MS          = 250;    // relay actuation + load settling
const unsigned long SENSE_INTERVAL_MS  = 100;
const unsigned long HEARTBEAT_MS       = 30000;
const unsigned long REZERO_OFF_MIN_MS  = 2000;
const unsigned long STAGGER_MS         = 100;
const unsigned long DEBOUNCE_MS        = 50;
const unsigned long MQTT_RETRY_MS      = 3000;
const unsigned long WIFI_BOOT_LIMIT_MS = 30000;
const unsigned long WIFI_RETRY_MS      = 10000;

// ---------------------------------------------------------------------------
//  State
// ---------------------------------------------------------------------------
// Commanded state: what the user asked for / what the GPIO is driven to.
bool          cmdOn[NUM_CH]    = { false, false, false, false };
unsigned long offSince[NUM_CH] = { 0, 0, 0, 0 };

// Measured state, one per channel (unused entries where no sensor is fitted).
struct SensorState {
  bool    zeroValid;
  float   zero_mV;
  int     flow;        // FLOW_* value
  int     mA;
  int     pendingVal;  // candidate flow value waiting for confirmation
  uint8_t pendingCnt;
};
SensorState sens[NUM_CH];

WiFiClient   net;
PubSubClient mqtt(net);
char clientId[32];

// Requests raised by the MQTT callback / button, executed in loop() so that the
// callback never blocks.
volatile bool allOffRequested = false;
volatile bool statusRequested = false;

bool          settling           = false;
unsigned long settleUntil        = 0;
bool          publishAfterSettle = false;
uint8_t       readingsSinceSettle = 0;
bool          stateChanged       = false;

unsigned long lastSense         = 0;
unsigned long lastHeartbeat     = 0;
unsigned long lastMqttAttempt   = 0;
unsigned long lastWifiAttempt   = 0;
bool          wifiWasUp         = false;

// ============================================================================
//  Outputs
// ============================================================================
void initOutputs() {
  // ESP32 pins float during reset; an active-low module reads that as ON.
  // Latch the OFF level into the output register before enabling the driver,
  // so the pin goes straight from floating to OFF with no glitch.
  for (int i = 0; i < NUM_CH; i++) {
    digitalWrite(CH_PIN[i], RELAY_OFF);
    pinMode(CH_PIN[i], OUTPUT);
    digitalWrite(CH_PIN[i], RELAY_OFF);
  }
}

void setChannel(int i, bool on) {
  if (cmdOn[i] && !on) offSince[i] = millis();
  cmdOn[i] = on;
  digitalWrite(CH_PIN[i], on ? RELAY_ON : RELAY_OFF);
  Serial.printf("CH%d -> %s\n", i + 1, on ? "ON" : "OFF");
}

// After any switching, hold off measuring for SETTLE_MS, then collect enough
// readings to confirm the new measured state before publishing.
void beginSettle() {
  settling            = true;
  settleUntil         = millis() + SETTLE_MS;
  publishAfterSettle  = true;
  readingsSinceSettle = 0;
  for (int i = 0; i < NUM_CH; i++) sens[i].pendingCnt = 0;
}

void allOff() {
  Serial.println("ALL OFF");
  bool first = true;
  for (int i = 0; i < NUM_CH; i++) {
    if (!cmdOn[i]) continue;
    // Four coils releasing together sag the 5 V rail.
    if (!first) delay(STAGGER_MS);
    setChannel(i, false);
    first = false;
  }
  beginSettle();
}

// ============================================================================
//  Current sensing
// ============================================================================
// analogReadMilliVolts() applies the chip's factory ADC calibration.
float readAvg_mV(int pin, int samples) {
  uint32_t sum = 0;
  for (int n = 0; n < samples; n++) {
    sum += analogReadMilliVolts(pin);
    delayMicroseconds(SAMPLE_GAP_US);
  }
  return (float)sum / samples;
}

bool readingHealthy(float mv) {
  return mv >= HEALTH_MIN_MV && mv <= HEALTH_MAX_MV;
}

void initSensors() {
  for (int i = 0; i < NUM_CH; i++) {
    SensorState& s = sens[i];
    s.zeroValid  = false;
    s.zero_mV    = 0;
    s.mA         = -1;
    s.pendingVal = FLOW_OFF;
    s.pendingCnt = 0;

    if (CH_SENSOR[i] < 0) {
      s.flow = FLOW_NO_SENSOR;
      continue;
    }

    analogSetPinAttenuation(CH_SENSOR[i], ADC_11db);   // ~0-3.1 V range
    // All relays are off here, so this is the true zero-current output.
    float z = readAvg_mV(CH_SENSOR[i], SAMPLES_ZERO);

    // A floating (unplugged) pin reads ~150 mV. Storing that as zero would make
    // every later reading look like ~12 A of phantom current.
    if (z >= ZERO_MIN_MV && z <= ZERO_MAX_MV) {
      s.zeroValid = true;
      s.zero_mV   = z;
      s.flow      = FLOW_OFF;
      s.mA        = 0;
      Serial.printf("CH%d sensor zero %.1f mV\n", i + 1, z);
    } else {
      s.flow = FLOW_BAD;
      Serial.printf("CH%d sensor zero %.1f mV out of range - sensor marked unavailable\n",
                    i + 1, z);
    }
  }
}

// Take one reading on channel i and run it through health check, hysteresis
// and confirmation. Returns true if the reported flow value changed.
bool measureChannel(int i) {
  SensorState& s = sens[i];
  if (CH_SENSOR[i] < 0 || !s.zeroValid) return false;

  float mv = readAvg_mV(CH_SENSOR[i], SAMPLES_READING);

  if (!readingHealthy(mv)) {
    s.pendingCnt = 0;
    s.mA = -1;
    if (s.flow != FLOW_BAD) {
      s.flow = FLOW_BAD;
      Serial.printf("CH%d sensor reading %.1f mV implausible - sensor fault\n", i + 1, mv);
      return true;
    }
    return false;
  }

  // SIGNED delta - never abs(). With the relay energised and no load, this
  // hardware reads about -22 mV (relay coil disturbance); abs() would turn that
  // into phantom current. This relies on polarity: IP+ / IP- must stay wired so
  // that real load current gives a POSITIVE delta.
  float rawDelta = mv - s.zero_mV;
#if USE_ABS_DELTA
  // TEST MODE: magnitude only. Polarity-independent, but the ~-22 mV relay-coil
  // artifact on an energised, unloaded channel will now exceed the 20 mV threshold.
  float delta = fabsf(rawDelta);
#else
  float delta = rawDelta;
#endif
  s.mA = delta > 0 ? (int)lroundf(delta * 1000.0f / MV_PER_AMP) : 0;

#if SENSOR_DEBUG
  static unsigned long lastDbg[NUM_CH] = {};
  if (millis() - lastDbg[i] >= 1000) {
    lastDbg[i] = millis();
    Serial.printf("[dbg] CH%d cmd=%d read=%.1f zero=%.1f raw=%+.1f used=%+.1f mV flow=%d\n",
                  i + 1, cmdOn[i] ? 1 : 0, mv, s.zero_mV, rawDelta, delta, s.flow);
  }
#endif

  int candidate;
  if (s.flow == FLOW_ON) candidate = (delta >= OFF_THRESHOLD_MV) ? FLOW_ON : FLOW_OFF;
  else                   candidate = (delta >= ON_THRESHOLD_MV)  ? FLOW_ON : FLOW_OFF;

  if (candidate == s.flow) {
    s.pendingCnt = 0;
    return false;
  }
  if (s.pendingCnt == 0 || candidate != s.pendingVal) {
    s.pendingVal = candidate;
    s.pendingCnt = 1;
  } else {
    s.pendingCnt++;
  }
  if (s.pendingCnt < CONFIRM_READINGS) return false;

  s.flow = candidate;
  s.pendingCnt = 0;
  Serial.printf("CH%d measured flow -> %d (delta %.1f mV)\n", i + 1, s.flow, delta);
  return true;
}

// Nudge the stored zero toward the current reading on channels that have been
// commanded OFF for a while, to track the ACS712's thermal drift.
void rezeroDrift() {
  for (int i = 0; i < NUM_CH; i++) {
    SensorState& s = sens[i];
    if (CH_SENSOR[i] < 0 || !s.zeroValid || cmdOn[i]) continue;
    if (millis() - offSince[i] < REZERO_OFF_MIN_MS) continue;
    // Off but current confirmed flowing = welded relay. Re-zeroing would slowly
    // absorb that current into the baseline and hide the fault.
    if (s.flow != FLOW_OFF) continue;

    float mv = readAvg_mV(CH_SENSOR[i], SAMPLES_READING);
    if (!readingHealthy(mv)) continue;

    float z = (s.zero_mV * 15.0f + mv) / 16.0f;
    if (z >= ZERO_MIN_MV && z <= ZERO_MAX_MV) s.zero_mV = z;
  }
}

// Load fault: a sensed channel whose measured state disagrees with its command.
// Sensor faults (FLOW_BAD) and unsensed channels never count.
bool loadFault() {
  for (int i = 0; i < NUM_CH; i++) {
    int f = sens[i].flow;
    if (f != FLOW_ON && f != FLOW_OFF) continue;
    if ((f == FLOW_ON) != cmdOn[i]) return true;
  }
  return false;
}

// ============================================================================
//  MQTT
// ============================================================================
void publishState(bool retained) {
  if (!mqtt.connected()) return;

  JsonDocument doc;
  JsonArray ch   = doc["ch"].to<JsonArray>();
  JsonArray flow = doc["flow"].to<JsonArray>();
  JsonArray mA   = doc["mA"].to<JsonArray>();
  for (int i = 0; i < NUM_CH; i++) {
    int f = sens[i].flow;
    ch.add(cmdOn[i] ? 1 : 0);
    flow.add(f);
    mA.add((f == FLOW_ON || f == FLOW_OFF) ? sens[i].mA : -1);
  }
  doc["fault"] = loadFault() ? 1 : 0;
  doc["up"]    = (uint32_t)(esp_timer_get_time() / 1000000ULL);

  char buf[256];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  bool ok = mqtt.publish(TOPIC_STATE, (const uint8_t*)buf, n, retained);
  Serial.printf("-> %s %s%s\n", buf, retained ? "(retained)" : "", ok ? "" : " PUBLISH FAILED");
}

void onMqttMessage(char* topic, byte* payload, unsigned int len) {
  if (strcmp(topic, TOPIC_CMD) != 0) return;
  Serial.printf("<- %.*s\n", (int)len, (const char*)payload);

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, (const char*)payload, len);
  if (err) {
    Serial.printf("   rejected: bad JSON (%s)\n", err.c_str());
    return;
  }
  if (!doc.is<JsonObject>()) {
    Serial.println("   rejected: not a JSON object");
    return;
  }

  if (!doc["cmd"].isNull()) {
    const char* cmd = doc["cmd"].as<const char*>();
    if (cmd == nullptr)                     Serial.println("   rejected: cmd not a string");
    else if (strcmp(cmd, "all_off") == 0)   allOffRequested = true;
    else if (strcmp(cmd, "status") == 0)    statusRequested = true;
    else                                    Serial.printf("   rejected: unknown cmd '%s'\n", cmd);
    return;
  }

  // is<int>() is false for floats, strings, bools and out-of-range numbers.
  if (!doc["ch"].is<int>() || !doc["val"].is<int>()) {
    Serial.println("   rejected: ch/val missing or not integers");
    return;
  }
  int ch  = doc["ch"].as<int>();
  int val = doc["val"].as<int>();
  if (ch < 1 || ch > NUM_CH) {
    Serial.printf("   rejected: channel %d out of range\n", ch);
    return;
  }
  if (val != 0 && val != 1) {
    Serial.printf("   rejected: val %d not 0/1\n", val);
    return;
  }

  setChannel(ch - 1, val == 1);
  beginSettle();   // publish happens from loop() once the reading is settled
}

bool mqttConnect() {
  Serial.printf("MQTT connecting to %s as %s ... ", MQTT_BROKER, clientId);
  // Last will: broker publishes retained "offline" if we vanish.
  bool ok = mqtt.connect(clientId, nullptr, nullptr,
                         TOPIC_STATUS, 1, true, "offline", true);
  if (!ok) {
    Serial.printf("failed, rc=%d\n", mqtt.state());
    return false;
  }
  Serial.println("connected");
  mqtt.publish(TOPIC_STATUS, "online", true);
  mqtt.subscribe(TOPIC_CMD, 1);
  publishState(true);
  return true;
}

// ============================================================================
//  Wi-Fi  (kept self-contained: a SoftAP fallback will be added here later)
// ============================================================================
void wifiConnectAtBoot() {
  Serial.printf("Wi-Fi connecting to \"%s\"", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - t0 > WIFI_BOOT_LIMIT_MS) {
      Serial.println("\nWi-Fi timeout - restarting");
      ESP.restart();
    }
    delay(250);
    Serial.print('.');
  }
  wifiWasUp = true;
  Serial.printf("\nWi-Fi OK  IP %s  RSSI %d dBm\n",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());
}

// Non-blocking link supervision. Returns true while Wi-Fi is up.
bool wifiService() {
  bool up = WiFi.status() == WL_CONNECTED;
  if (up != wifiWasUp) {
    wifiWasUp = up;
    if (up) Serial.printf("Wi-Fi reconnected  IP %s\n", WiFi.localIP().toString().c_str());
    else  { Serial.println("Wi-Fi lost"); lastWifiAttempt = millis(); }
  }
  if (!up && millis() - lastWifiAttempt >= WIFI_RETRY_MS) {
    lastWifiAttempt = millis();
    Serial.println("Wi-Fi retry");
    WiFi.reconnect();
  }
  return up;
}

void mqttService(bool wifiUp) {
  if (wifiUp) {
    if (mqtt.connected()) {
      mqtt.loop();
    } else if (lastMqttAttempt == 0 || millis() - lastMqttAttempt >= MQTT_RETRY_MS) {
      lastMqttAttempt = millis();
      if (mqttConnect()) mqtt.loop();
    }
  }
  digitalWrite(PIN_LED, mqtt.connected() ? HIGH : LOW);
}

// ============================================================================
//  Button
// ============================================================================
void buttonService() {
  static int lastRaw = HIGH;
  static int stable  = HIGH;
  static unsigned long changedAt = 0;

  int raw = digitalRead(PIN_BUTTON);
  if (raw != lastRaw) {
    lastRaw   = raw;
    changedAt = millis();
  } else if (raw != stable && millis() - changedAt >= DEBOUNCE_MS) {
    stable = raw;
    if (stable == LOW) {
      Serial.println("master button pressed");
      allOffRequested = true;   // same path as the MQTT all_off
    }
  }
}

// ============================================================================
//  Sensing / publishing scheduler
// ============================================================================
void senseService() {
  if (settling) {
    if ((long)(millis() - settleUntil) < 0) return;
    settling  = false;
    lastSense = millis() - SENSE_INTERVAL_MS;   // measure immediately
  }
  if (millis() - lastSense < SENSE_INTERVAL_MS) return;
  lastSense = millis();

  for (int i = 0; i < NUM_CH; i++) {
    if (measureChannel(i)) stateChanged = true;
  }

  if (publishAfterSettle && ++readingsSinceSettle >= CONFIRM_READINGS) {
    publishAfterSettle = false;
    stateChanged = true;
  }
}

void publishService() {
  // While a post-switch measurement is in progress, hold everything until the
  // new measured state is confirmed - otherwise we'd publish a transient fault.
  if (publishAfterSettle) {
    statusRequested = false;
    return;
  }
  if (stateChanged) {
    stateChanged    = false;
    statusRequested = false;
    publishState(true);
  } else if (statusRequested) {
    statusRequested = false;
    publishState(false);
  }
}

void heartbeatService() {
  if (millis() - lastHeartbeat < HEARTBEAT_MS) return;
  lastHeartbeat = millis();
  if (settling || publishAfterSettle) return;   // a retained publish is imminent
  rezeroDrift();
  publishState(false);
}

// ============================================================================
void setup() {
  initOutputs();   // first - before anything else can run

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  Serial.begin(115200);
  delay(300);
  Serial.println("\n\n=== Smart Home Automation - ESP32 ===");

  // Client ID from the factory MAC: two clients sharing an ID on a public
  // broker kick each other off in an endless loop.
  uint64_t mac = ESP.getEfuseMac();
  snprintf(clientId, sizeof(clientId), "esp32-home-%04X%08X",
           (unsigned)(uint16_t)(mac >> 32), (unsigned)(uint32_t)mac);

  wifiConnectAtBoot();
  initSensors();   // zero measured under operating conditions (Wi-Fi on, relays off)

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setBufferSize(512);

  lastHeartbeat = millis();
  lastSense     = millis();
}

void loop() {
  bool wifiUp = wifiService();
  mqttService(wifiUp);
  buttonService();

  if (allOffRequested) {
    allOffRequested = false;
    allOff();
  }

  senseService();
  publishService();
  heartbeatService();
}

// // ---- set this to match your module ----
// #include <Arduino.h>
// const float MV_PER_AMP = 185.0;   // 05B=185, 20A=100, 30A=66

// const int PIN_CURRENT = 34;       // ADC1 only. 35 is the second one.
// const int PIN_RELAY   = 16;       // channel 1, so we can toggle it from here

// uint32_t zero_mV = 0;             // measured at startup, relay off

// // Average a lot of samples. The ACS712 is noisy and the ESP32 ADC more so.
// // analogReadMilliVolts() uses the chip's factory calibration - much better
// // than scaling the raw count yourself.
// uint32_t readAvg_mV(int samples = 400) {
//   uint32_t sum = 0;
//   for (int i = 0; i < samples; i++) {
//     sum += analogReadMilliVolts(PIN_CURRENT);
//     delayMicroseconds(200);
//   }
//   return sum / samples;
// }

// void setup() {
//   // relay off first
//   digitalWrite(PIN_RELAY, HIGH);      // active-low module: HIGH = off
//   pinMode(PIN_RELAY, OUTPUT);
//   digitalWrite(PIN_RELAY, HIGH);

//   Serial.begin(115200);
//   delay(500);
//   Serial.println("\n\n=== ACS712 characterisation ===");

//   delay(1000);                        // let the sensor settle
//   zero_mV = readAvg_mV(1000);         // extra averaging for the zero point
//   Serial.printf("zero point: %u mV  (expect roughly 2500)\n\n", zero_mV);
//   Serial.println("relay | reading mV | delta mV | current A");
//   Serial.println("------+------------+----------+----------");
// }

// void loop() {
//   // 5 s off, 5 s on, repeating - so you can watch both states
//   static bool on = false;
//   static uint32_t lastToggle = 0;

//   if (millis() - lastToggle > 5000) {
//     lastToggle = millis();
//     on = !on;
//     digitalWrite(PIN_RELAY, on ? LOW : HIGH);
//     delay(300);                       // let the load settle after switching
//   }

//   uint32_t mv = readAvg_mV();
//   int32_t  delta = (int32_t)mv - (int32_t)zero_mV;
//   float    amps  = delta / MV_PER_AMP;

//   Serial.printf("%-5s | %10u | %8ld | %8.3f\n",
//                 on ? "ON" : "off", mv, (long)delta, amps);

//   delay(500);
// }

