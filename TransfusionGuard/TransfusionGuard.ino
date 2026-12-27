#include <WiFi.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <HX711.h>
#include <Wire.h>
#include <ESP32Servo.h>

#include "config.h"

#if ENABLE_LCD
  #include <LiquidCrystal_I2C.h>
  LiquidCrystal_I2C lcd(LCD_I2C_ADDR, LCD_COLS, LCD_ROWS);
#endif

// ---- Forward Declarations ----------------------------------------
void  readDropSensor();
void  registerDrop();
void  updateDripRate();
void  readLoadCell();
void  tareLoadCell();
void  readVitals();
float getBpCutoff(bool isPediatric, float ageYears);
float getRrCutoff(bool isPediatric, float ageYears);
bool  isTachypneic(float rr, bool isPediatric, float ageYears);
void  clampValve(const char* reason, bool manual);
void  releaseValve();
void  serviceOverrideButton();
void  updateLcd();
void  checkAlarms();
void  updateAlarmOutputs();
void  muteAlarm();
void  setupWiFi();
void  serviceWiFi();
void  blinkIpAddress();
void  setupWebServer();
void  buildStatusJson(char* out, size_t outSize);
void  pushStatusNow();
void  broadcastWebSocketUpdate();
void  serviceWebSocket();
void  handleSerialCommands();

// ---- Drop Sensor -------------------------------------------------
struct DropSensor {
  float    signalEma    = 0.0f;
  float    baselineEma  = 0.0f;
  int      lastRaw      = 0;
  float    deviation    = 0.0f;
  bool     inDrop       = false;
  bool     seeded       = false;
  uint32_t dropStartUs  = 0;
  uint32_t lastSampleUs = 0;
  bool     beamBlocked  = false;
} drop;

// ---- Drip Rate ---------------------------------------------------
const uint8_t INTERVAL_BUFFER_SIZE = 8;

struct DripRate {
  uint32_t intervals[INTERVAL_BUFFER_SIZE] = {0};
  uint8_t  head        = 0;
  uint8_t  filled      = 0;
  uint32_t totalDrops  = 0;
  uint32_t lastDropMs  = 0;
  float    dropsPerMin = 0.0f;
  float    mlPerHour   = 0.0f;
  float    infusedMl   = 0.0f;
} rate;

// ---- Load Cell ---------------------------------------------------
HX711 loadCell;

struct BagWeight {
  float    grams         = 0.0f;
  float    remainingMl   = 0.0f;
  float    percentFull   = 0.0f;
  long     tareOffset    = 0;
  bool     seeded        = false;
  bool     sensorOk      = false;
  uint32_t lastReadMs    = 0;
  uint32_t lastAttemptMs = 0;
  long     lastRaw       = 0;
} bag;

// ---- Clinical Profile & Vitals (EMA Filtered) --------------------
struct PatientProfile {
  bool  isPediatric = DEFAULT_IS_PEDIATRIC;
  float ageYears    = DEFAULT_AGE_YEARS;
  float baselineBp  = DEFAULT_BASELINE_BP;
} patient;

struct VitalsState {
  float    bpRaw          = DEFAULT_BASELINE_BP;
  float    bpEma          = DEFAULT_BASELINE_BP;
  float    bpDropPct      = 0.0f;
  float    rrRaw          = 14.0f;
  float    rrEma          = 14.0f;
  float    tempRaw        = TEMP_DEFAULT_C;
  float    tempEma        = TEMP_DEFAULT_C;
  bool     seeded         = false;
  uint8_t  simPreset      = 0; // 0=Live ADC, 1=Normal, 2=Hypotension, 3=Tachypnea, 4=Fever
  uint32_t lastSampleMs   = 0;
  uint32_t breachSinceMs  = 0;
  char     lastReason[64] = "Vitals normal";
} vitals;

// ---- Servo Pinch Valve & Manual Override -------------------------
Servo pinchValve;

struct ValveState {
  bool     closed          = false;
  bool     latched         = false;
  bool     manualStop      = false;
  bool     lastRawBtn      = HIGH;
  bool     debouncedBtn    = HIGH;
  uint32_t lastBtnChangeMs = 0;
} valve;

// ---- Alarms ------------------------------------------------------
enum AlarmPriority : uint8_t {
  PRIORITY_NONE     = 0,
  PRIORITY_LOW      = 1,
  PRIORITY_MEDIUM   = 2,
  PRIORITY_HIGH     = 3,
  PRIORITY_CRITICAL = 4
};

enum AlarmCode : uint8_t {
  ALARM_NONE = 0,
  ALARM_SENSOR_FAULT,
  ALARM_BEAM_BLOCKED,
  ALARM_RATE_OUT_OF_RANGE,
  ALARM_LOW_VOLUME,
  ALARM_NO_FLOW,
  ALARM_MANUAL_STOP,
  ALARM_REACTION_STOP
};

struct AlarmState {
  AlarmCode     code                  = ALARM_NONE;
  AlarmPriority priority              = PRIORITY_NONE;
  uint32_t      rateOutOfRangeSinceMs = 0;
  uint32_t      mutedUntilMs          = 0;
  bool          outputOn              = false;
  uint32_t      patternLastToggleMs   = 0;
} alarmState;

// ---- System ------------------------------------------------------
struct SystemState {
  uint32_t bootMs        = 0;
  bool     wifiConnected = false;
  uint32_t lastWifiTryMs = 0;
  char     ipString[20]  = "0.0.0.0";
  bool     filesystemOk  = false;
} sys;

// ---- Web ---------------------------------------------------------
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
uint32_t lastBroadcastMs = 0;
uint32_t lastWsCleanupMs = 0;

// ==================================================================
// SECTION 1 — Clinical Thresholds, Vitals EMA & Pinch Valve
// ==================================================================

float getBpCutoff(bool isPediatric, float ageYears) {
  if (!isPediatric || ageYears >= 11.0f) return 90.0f;
  if (ageYears < 1.0f)                   return 70.0f;
  return 70.0f + (2.0f * ageYears); // 1 to 10 years
}

float getRrCutoff(bool isPediatric, float ageYears) {
  if (!isPediatric)      return 20.0f; // Adult: > 20 bpm
  if (ageYears < 0.167f) return 60.0f; // < 2 months: >= 60 bpm
  if (ageYears < 1.0f)   return 50.0f; // 2 - 12 months: >= 50 bpm
  if (ageYears < 5.0f)   return 40.0f; // 1 - 5 years: >= 40 bpm
  return 30.0f;                        // >= 5 years: >= 30 bpm
}

bool isTachypneic(float rr, bool isPediatric, float ageYears) {
  float limit = getRrCutoff(isPediatric, ageYears);
  return isPediatric ? (rr >= limit) : (rr > limit);
}

void clampValve(const char* reason, bool manual) {
  if (valve.closed && valve.latched) return;

  valve.closed     = true;
  valve.latched    = true;
  valve.manualStop = manual;
  strncpy(vitals.lastReason, reason, sizeof(vitals.lastReason) - 1);
  vitals.lastReason[sizeof(vitals.lastReason) - 1] = '\0';

  pinchValve.write(SERVO_ANGLE_CLOSED);
  Serial.printf("[VALVE] CLAMPED (%s): %s\n", manual ? "MANUAL" : "AUTO", vitals.lastReason);
  pushStatusNow();
}

void releaseValve() {
  valve.closed         = false;
  valve.latched        = false;
  valve.manualStop     = false;
  vitals.breachSinceMs = 0;
  rate.lastDropMs      = millis(); // Prevent instant false NO_FLOW on resume
  strncpy(vitals.lastReason, "Vitals normal", sizeof(vitals.lastReason) - 1);

  pinchValve.write(SERVO_ANGLE_OPEN);
  Serial.println(F("[VALVE] RELEASED — infusion resumed."));
  pushStatusNow();
}

void readVitals() {
  uint32_t nowMs = millis();
  if (nowMs - vitals.lastSampleMs < VITALS_INTERVAL_MS) return;
  vitals.lastSampleMs = nowMs;

  // 1. Acquire raw vitals (live ADC1 potentiometers or serial test presets)
  switch (vitals.simPreset) {
    case 1: // Normal
      vitals.bpRaw = 120.0f; vitals.rrRaw = 14.0f; vitals.tempRaw = 36.6f;
      break;
    case 2: // Hypotension / Anaphylaxis
      vitals.bpRaw = 78.0f;  vitals.rrRaw = 16.0f; vitals.tempRaw = 36.6f;
      break;
    case 3: // Tachypnea
      vitals.bpRaw = 118.0f; vitals.rrRaw = 28.0f; vitals.tempRaw = 36.6f;
      break;
    case 4: // Acute febrile reaction
      vitals.bpRaw = 118.0f; vitals.rrRaw = 16.0f; vitals.tempRaw = 38.6f;
      break;
    default: { // Live ADC1 potentiometers (safe with Wi-Fi)
      int adcBp = analogRead(PIN_BP_POT);
      int adcRr = analogRead(PIN_RR_POT);
      vitals.bpRaw   = 40.0f + (adcBp / 4095.0f) * 120.0f; // 40 - 160 mmHg
      vitals.rrRaw   = 8.0f  + (adcRr / 4095.0f) * 57.0f;  // 8 - 65 bpm
      vitals.tempRaw = TEMP_DEFAULT_C;                     // Hook MAX30205/DS18B20 here
      break;
    }
  }

  // 2. Exponential Moving Average (EMA) smoothing to reject single-sample noise
  if (!vitals.seeded) {
    vitals.bpEma   = vitals.bpRaw;
    vitals.rrEma   = vitals.rrRaw;
    vitals.tempEma = vitals.tempRaw;
    vitals.seeded  = true;
  } else {
    vitals.bpEma   += EMA_ALPHA_BP   * (vitals.bpRaw   - vitals.bpEma);
    vitals.rrEma   += EMA_ALPHA_RR   * (vitals.rrRaw   - vitals.rrEma);
    vitals.tempEma += EMA_ALPHA_TEMP * (vitals.tempRaw - vitals.tempEma);
  }

  vitals.bpDropPct = ((patient.baselineBp - vitals.bpEma) / patient.baselineBp) * 100.0f;
  if (vitals.bpDropPct < 0.0f) vitals.bpDropPct = 0.0f;

  // 3. Evaluate clinical thresholds with 3-second persistence window
  if (valve.latched) return; // Already clamped; await manual clinical release

  float bpLimit = getBpCutoff(patient.isPediatric, patient.ageYears);
  char  reasonBuf[64] = "";
  bool  breached = false;

  if (vitals.bpEma < bpLimit) {
    breached = true;
    snprintf(reasonBuf, sizeof(reasonBuf), "Hypotension: BP %.0f < %.0f mmHg",
             vitals.bpEma, bpLimit);
  } else if (vitals.bpDropPct >= BP_DROP_CUTOFF_PCT) {
    breached = true;
    snprintf(reasonBuf, sizeof(reasonBuf), "BP dropped %.0f%% from baseline",
             vitals.bpDropPct);
  } else if (isTachypneic(vitals.rrEma, patient.isPediatric, patient.ageYears)) {
    breached = true;
    snprintf(reasonBuf, sizeof(reasonBuf), "Tachypnea: RR %.0f bpm",
             vitals.rrEma);
  } else if (vitals.tempEma >= TEMP_FEVER_CUTOFF_C) {
    breached = true;
    snprintf(reasonBuf, sizeof(reasonBuf), "Febrile spike: %.1f C",
             vitals.tempEma);
  }

  if (breached) {
    if (vitals.breachSinceMs == 0) {
      vitals.breachSinceMs = nowMs;
      Serial.printf("[vitals] Potential breach (%s) — confirming for %lu ms...\n",
                    reasonBuf, REACTION_PERSIST_MS);
    } else if (nowMs - vitals.breachSinceMs >= REACTION_PERSIST_MS) {
      clampValve(reasonBuf, false);
    }
  } else {
    vitals.breachSinceMs = 0; // False dip recovered before persistence window
  }
}

void serviceOverrideButton() {
  uint32_t nowMs = millis();
  bool reading = digitalRead(PIN_OVERRIDE_BTN);

  if (reading != valve.lastRawBtn) {
    valve.lastBtnChangeMs = nowMs;
    valve.lastRawBtn      = reading;
  }

  if ((nowMs - valve.lastBtnChangeMs) >= BTN_DEBOUNCE_MS && reading != valve.debouncedBtn) {
    valve.debouncedBtn = reading;
    if (valve.debouncedBtn == LOW) {
      if (valve.latched) releaseValve();
      else               clampValve("Manual emergency stop", true);
    }
  }
}

void updateLcd() {
#if ENABLE_LCD
  static uint32_t lastLcdMs = 0;
  uint32_t nowMs = millis();
  if (nowMs - lastLcdMs < LCD_UPDATE_INTERVAL_MS) return;
  lastLcdMs = nowMs;

  char line0[17];
  char line1[17];

  if (valve.latched) {
    snprintf(line0, sizeof(line0), "!! INFUSION STOP");
    snprintf(line1, sizeof(line1), "%-16.16s", vitals.lastReason);
  } else {
    snprintf(line0, sizeof(line0), "BP:%3.0f RR:%2.0f %s",
             vitals.bpEma, vitals.rrEma,
             (alarmState.code == ALARM_NONE) ? "OK " : "ALM");
    snprintf(line1, sizeof(line1), "D:%2.0f/m  T:%4.1fC",
             rate.dropsPerMin, vitals.tempEma);
  }

  lcd.setCursor(0, 0); lcd.print(line0);
  lcd.setCursor(0, 1); lcd.print(line1);
#endif
}

// ==================================================================
// SECTION 2 — Drop Sensor (Dual-EMA Baseline Tracking)
// ==================================================================

void readDropSensor() {
  uint32_t nowUs = micros();
  if (nowUs - drop.lastSampleUs < LDR_SAMPLE_INTERVAL_US) return;
  drop.lastSampleUs = nowUs;

  int raw = analogRead(PIN_LDR);
  drop.lastRaw = raw;

  if (!drop.seeded) {
    drop.signalEma   = raw;
    drop.baselineEma = raw;
    drop.seeded      = true;
    return;
  }

  drop.signalEma += EMA_ALPHA_SIGNAL * (raw - drop.signalEma);
  if (!drop.inDrop) {
    drop.baselineEma += EMA_ALPHA_BASELINE * (raw - drop.baselineEma);
  }

  drop.deviation = DROP_DARKENS_SENSOR
                     ? (drop.baselineEma - drop.signalEma)
                     : (drop.signalEma - drop.baselineEma);

#if DEBUG_DROP_SENSOR
  static uint32_t lastPlotMs = 0;
  if (millis() - lastPlotMs >= 20) {
    lastPlotMs = millis();
    Serial.printf("%d %.0f %.0f\n", raw, drop.baselineEma, drop.deviation);
  }
#endif

  if (!drop.inDrop) {
    bool aboveEnter = drop.deviation > DROP_ENTER_THRESHOLD;
    bool debounceOk = (millis() - rate.lastDropMs) >= DROP_MIN_INTERVAL_MS;
    if (aboveEnter && debounceOk) {
      drop.inDrop      = true;
      drop.dropStartUs = nowUs;
    }
  } else {
    uint32_t elapsedUs = nowUs - drop.dropStartUs;
    if (drop.deviation < DROP_EXIT_THRESHOLD) {
      drop.inDrop      = false;
      drop.beamBlocked = false;
      if (elapsedUs >= DROP_MIN_DURATION_US && elapsedUs <= DROP_MAX_DURATION_US) {
        registerDrop();
      }
    } else if (elapsedUs > DROP_MAX_DURATION_US) {
      drop.inDrop      = false;
      drop.beamBlocked = true;
    }
  }
}

void registerDrop() {
  uint32_t nowMs = millis();
  if (rate.lastDropMs != 0) {
    uint32_t interval = nowMs - rate.lastDropMs;
    rate.intervals[rate.head] = interval;
    rate.head = (rate.head + 1) % INTERVAL_BUFFER_SIZE;
    if (rate.filled < INTERVAL_BUFFER_SIZE) rate.filled++;
  }
  rate.lastDropMs = nowMs;
  rate.totalDrops++;
}

void updateDripRate() {
  static uint32_t lastUpdateMs = 0;
  uint32_t nowMs = millis();
  if (nowMs - lastUpdateMs < 200) return;
  lastUpdateMs = nowMs;

  uint32_t sinceLastDrop = (rate.lastDropMs == 0) ? nowMs : (nowMs - rate.lastDropMs);

  if (rate.filled == 0 || sinceLastDrop > NO_FLOW_TIMEOUT_MS) {
    rate.dropsPerMin = 0.0f;
  } else {
    uint32_t sum = 0;
    for (uint8_t i = 0; i < rate.filled; i++) sum += rate.intervals[i];
    float meanIntervalMs = (float)sum / rate.filled;
    if (sinceLastDrop > meanIntervalMs) meanIntervalMs = sinceLastDrop;
    rate.dropsPerMin = (meanIntervalMs > 0.0f) ? (60000.0f / meanIntervalMs) : 0.0f;
  }

  rate.mlPerHour = (rate.dropsPerMin / DROPS_PER_ML) * 60.0f;
  rate.infusedMl = (float)rate.totalDrops / DROPS_PER_ML;
}

// ==================================================================
// SECTION 3 — Load Cell (HX711)
// ==================================================================

void readLoadCell() {
  uint32_t nowMs = millis();
  if (nowMs - bag.lastAttemptMs < LOADCELL_INTERVAL_MS) return;
  bag.lastAttemptMs = nowMs;

  if (!loadCell.is_ready()) {
    if (nowMs - bag.lastReadMs > LOADCELL_TIMEOUT_MS) bag.sensorOk = false;
    return;
  }

  long raw       = loadCell.read();
  bag.lastRaw    = raw;
  bag.lastReadMs = nowMs;
  bag.sensorOk   = true;

  float grams = (float)(raw - bag.tareOffset) / LOADCELL_CALIBRATION_FACTOR;
  if (!bag.seeded) {
    bag.grams  = grams;
    bag.seeded = true;
  } else {
    bag.grams += EMA_ALPHA_WEIGHT * (grams - bag.grams);
  }

  bag.remainingMl = bag.grams - TARE_HARDWARE_WEIGHT_G;
  if (bag.remainingMl < 0.0f) bag.remainingMl = 0.0f;

  bag.percentFull = (bag.remainingMl / BAG_NOMINAL_VOLUME_ML) * 100.0f;
  if (bag.percentFull > 100.0f) bag.percentFull = 100.0f;
  if (bag.percentFull < 0.0f)   bag.percentFull = 0.0f;
}

void tareLoadCell() {
  Serial.println(F("[scale] Taring — keep the hook still..."));
  const uint8_t SAMPLES = 10;
  long    sum      = 0;
  uint8_t got      = 0;
  uint32_t deadline = millis() + 2000;

  while (got < SAMPLES && millis() < deadline) {
    if (loadCell.is_ready()) {
      sum += loadCell.read();
      got++;
    }
  }

  if (got > 0) {
    bag.tareOffset = sum / got;
    bag.seeded     = false;
    bag.sensorOk   = true;
    bag.lastReadMs = millis();
    Serial.printf("[scale] Tare offset set to %ld (%u samples)\n", bag.tareOffset, got);
  } else {
    Serial.println(F("[scale] Tare FAILED — HX711 not responding."));
  }
}

// ==================================================================
// SECTION 4 — Alarms
// ==================================================================

AlarmPriority priorityOf(AlarmCode code) {
  switch (code) {
    case ALARM_REACTION_STOP:     return PRIORITY_CRITICAL;
    case ALARM_MANUAL_STOP:       return PRIORITY_CRITICAL;
    case ALARM_NO_FLOW:           return PRIORITY_HIGH;
    case ALARM_LOW_VOLUME:        return PRIORITY_MEDIUM;
    case ALARM_RATE_OUT_OF_RANGE: return PRIORITY_MEDIUM;
    case ALARM_BEAM_BLOCKED:      return PRIORITY_LOW;
    case ALARM_SENSOR_FAULT:      return PRIORITY_LOW;
    default:                      return PRIORITY_NONE;
  }
}

const char* alarmName(AlarmCode code) {
  switch (code) {
    case ALARM_REACTION_STOP:     return vitals.lastReason;
    case ALARM_MANUAL_STOP:       return "Manual emergency stop — valve clamped";
    case ALARM_NO_FLOW:           return "No flow detected";
    case ALARM_LOW_VOLUME:        return "Bag nearly empty";
    case ALARM_RATE_OUT_OF_RANGE: return "Drip rate out of range";
    case ALARM_BEAM_BLOCKED:      return "Drop sensor obstructed";
    case ALARM_SENSOR_FAULT:      return "Weight sensor not responding";
    default:                      return "Infusion normal";
  }
}

void checkAlarms() {
  static uint32_t lastCheckMs = 0;
  uint32_t nowMs = millis();
  if (nowMs - lastCheckMs < 100) return;
  lastCheckMs = nowMs;

  bool flowAlarmsArmed = ((nowMs - sys.bootMs) > STARTUP_GRACE_MS) && !valve.latched;

  AlarmCode worst = ALARM_NONE;
  auto consider = [&](AlarmCode candidate) {
    if (priorityOf(candidate) > priorityOf(worst)) worst = candidate;
  };

  if (valve.latched) {
    consider(valve.manualStop ? ALARM_MANUAL_STOP : ALARM_REACTION_STOP);
  }

  if (flowAlarmsArmed) {
    uint32_t sinceLastDrop = (rate.lastDropMs == 0)
                               ? (nowMs - sys.bootMs)
                               : (nowMs - rate.lastDropMs);
    if (sinceLastDrop > NO_FLOW_TIMEOUT_MS) consider(ALARM_NO_FLOW);
  }

  if (flowAlarmsArmed && rate.dropsPerMin > 0.0f) {
    bool outOfRange = (rate.dropsPerMin < RATE_MIN_DROPS_PER_MIN) ||
                      (rate.dropsPerMin > RATE_MAX_DROPS_PER_MIN);
    if (outOfRange) {
      if (alarmState.rateOutOfRangeSinceMs == 0) {
        alarmState.rateOutOfRangeSinceMs = nowMs;
      } else if (nowMs - alarmState.rateOutOfRangeSinceMs > RATE_ALARM_PERSIST_MS) {
        consider(ALARM_RATE_OUT_OF_RANGE);
      }
    } else {
      alarmState.rateOutOfRangeSinceMs = 0;
    }
  } else {
    alarmState.rateOutOfRangeSinceMs = 0;
  }

  if (bag.sensorOk && bag.seeded && bag.remainingMl < LOW_VOLUME_THRESHOLD_ML) {
    consider(ALARM_LOW_VOLUME);
  }

  if (!bag.sensorOk)    consider(ALARM_SENSOR_FAULT);
  if (drop.beamBlocked) consider(ALARM_BEAM_BLOCKED);

  if (worst != alarmState.code) {
    AlarmCode previous = alarmState.code;
    alarmState.code     = worst;
    alarmState.priority = priorityOf(worst);

    if (worst != ALARM_NONE && priorityOf(worst) > priorityOf(previous)) {
      alarmState.mutedUntilMs = 0;
    }

    alarmState.patternLastToggleMs = nowMs;
    alarmState.outputOn            = false;
    Serial.printf("[alarm] %s -> %s\n", alarmName(previous), alarmName(worst));
    pushStatusNow();
  }
}

void updateAlarmOutputs() {
  uint32_t nowMs = millis();

  if (alarmState.code == ALARM_NONE) {
    digitalWrite(PIN_BUZZER, LOW);
    digitalWrite(PIN_ALARM_LED, LOW);
    digitalWrite(PIN_OK_LED, HIGH);
    alarmState.outputOn = false;
    return;
  }

  digitalWrite(PIN_OK_LED, LOW);

  uint16_t onMs, offMs;
  switch (alarmState.priority) {
    case PRIORITY_CRITICAL: onMs = 150; offMs = 150;  break;
    case PRIORITY_HIGH:     onMs = 200; offMs = 200;  break;
    case PRIORITY_MEDIUM:   onMs = 250; offMs = 1250; break;
    default:                onMs = 100; offMs = 3000; break;
  }

  uint16_t phaseMs = alarmState.outputOn ? onMs : offMs;
  if (nowMs - alarmState.patternLastToggleMs >= phaseMs) {
    alarmState.patternLastToggleMs = nowMs;
    alarmState.outputOn = !alarmState.outputOn;
  }

  bool muted = (nowMs < alarmState.mutedUntilMs);
  digitalWrite(PIN_BUZZER,    (alarmState.outputOn && !muted) ? HIGH : LOW);
  digitalWrite(PIN_ALARM_LED,  alarmState.outputOn            ? HIGH : LOW);
}

void muteAlarm() {
  alarmState.mutedUntilMs = millis() + ALARM_MUTE_DURATION_MS;
  Serial.printf("[alarm] Buzzer muted for %lu s\n", ALARM_MUTE_DURATION_MS / 1000UL);
}

// ==================================================================
// SECTION 5 — Wi-Fi
// ==================================================================

void setupWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setHostname(MDNS_HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  sys.lastWifiTryMs = millis();
  Serial.printf("[wifi] Connecting to \"%s\"...\n", WIFI_SSID);
}

void serviceWiFi() {
  static uint32_t lastCheckMs = 0;
  uint32_t nowMs = millis();
  if (nowMs - lastCheckMs < 500) return;
  lastCheckMs = nowMs;

  bool connectedNow = (WiFi.status() == WL_CONNECTED);

  if (connectedNow && !sys.wifiConnected) {
    sys.wifiConnected = true;
    strncpy(sys.ipString, WiFi.localIP().toString().c_str(), sizeof(sys.ipString) - 1);
    sys.ipString[sizeof(sys.ipString) - 1] = '\0';

    Serial.println(F("\n======================================================"));
    Serial.printf ("  DASHBOARD:  http://%s\n", sys.ipString);
    Serial.printf ("  OR TRY:     http://%s.local\n", MDNS_HOSTNAME);
    Serial.println(F("======================================================\n"));

    if (MDNS.begin(MDNS_HOSTNAME)) {
      MDNS.addService("http", "tcp", 80);
    }
    blinkIpAddress();

  } else if (!connectedNow && sys.wifiConnected) {
    sys.wifiConnected = false;
    Serial.println(F("[wifi] Connection lost. Local monitoring continues."));
  } else if (!connectedNow && (nowMs - sys.lastWifiTryMs > WIFI_RETRY_INTERVAL_MS)) {
    sys.lastWifiTryMs = nowMs;
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

void blinkIpAddress() {
  uint8_t lastOctet = WiFi.localIP()[3];
  char digits[4];
  snprintf(digits, sizeof(digits), "%u", lastOctet);
  delay(500);
  for (uint8_t i = 0; digits[i] != '\0'; i++) {
    uint8_t n = digits[i] - '0';
    if (n == 0) {
      digitalWrite(PIN_ALARM_LED, HIGH); delay(700);
      digitalWrite(PIN_ALARM_LED, LOW);  delay(300);
    } else {
      for (uint8_t b = 0; b < n; b++) {
        digitalWrite(PIN_ALARM_LED, HIGH); delay(180);
        digitalWrite(PIN_ALARM_LED, LOW);  delay(220);
      }
    }
    delay(700);
  }
  digitalWrite(PIN_ALARM_LED, LOW);
}

// ==================================================================
// SECTION 6 — Web Server & WebSocket
// ==================================================================

void handleWebSocketCommand(const char* msg) {
  Serial.printf("[ws] Command: %s\n", msg);

  if      (strcmp(msg, "mute")    == 0) muteAlarm();
  else if (strcmp(msg, "tare")    == 0) tareLoadCell();
  else if (strcmp(msg, "clamp")   == 0) clampValve("Remote emergency clamp", true);
  else if (strcmp(msg, "release") == 0) releaseValve();
  else if (strncmp(msg, "profile:", 8) == 0) {
    int   pedsInt = 0;
    float ageVal  = DEFAULT_AGE_YEARS;
    float baseVal = DEFAULT_BASELINE_BP;
    if (sscanf(msg + 8, "%d:%f:%f", &pedsInt, &ageVal, &baseVal) == 3) {
      patient.isPediatric  = (pedsInt != 0);
      patient.ageYears     = constrain(ageVal, 0.05f, 120.0f);
      patient.baselineBp   = constrain(baseVal, 50.0f, 220.0f);
      vitals.breachSinceMs = 0;
      Serial.printf("[profile] %s | Age: %.2f yr | Base BP: %.0f mmHg\n",
                    patient.isPediatric ? "Pediatric" : "Adult",
                    patient.ageYears, patient.baselineBp);
    }
  } else if (strcmp(msg, "reset") == 0) {
    rate.totalDrops = 0;
    rate.filled     = 0;
    rate.head       = 0;
    rate.lastDropMs = millis();
    rate.infusedMl  = 0.0f;
  }

  pushStatusNow();
}

void onWebSocketEvent(AsyncWebSocket* srv, AsyncWebSocketClient* client,
                      AwsEventType type, void* arg, uint8_t* data, size_t len) {
  if (type == WS_EVT_DATA) {
    AwsFrameInfo* info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len &&
        info->opcode == WS_TEXT && len < 64) {
      char buf[64];
      memcpy(buf, data, len);
      buf[len] = '\0';
      handleWebSocketCommand(buf);
    }
  }
}

void setupWebServer() {
  if (!LittleFS.begin(true)) {
    Serial.println(F("[fs] LittleFS mount FAILED."));
    sys.filesystemOk = false;
  } else {
    sys.filesystemOk = LittleFS.exists("/index.html");
    Serial.println(sys.filesystemOk ? F("[fs] LittleFS mounted, /index.html found.")
                                    : F("[fs] /index.html missing — upload data/ folder!"));
  }

  ws.onEvent(onWebSocketEvent);
  server.addHandler(&ws);

  if (sys.filesystemOk) {
    server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  } else {
    server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
      req->send(200, "text/html",
        "<body style='background:#06090C;color:#DDE7EE;font:16px system-ui;padding:2rem'>"
        "<h1 style='color:#F5C451'>Upload data/index.html to LittleFS</h1></body>");
    });
  }

  server.on("/status", HTTP_GET, [](AsyncWebServerRequest* req) {
    char buf[512];
    buildStatusJson(buf, sizeof(buf));
    req->send(200, "application/json", buf);
  });

  server.onNotFound([](AsyncWebServerRequest* req) {
    req->send(404, "text/plain", "Not found");
  });

  server.begin();
  Serial.println(F("[http] Web server started on port 80."));
}

void buildStatusJson(char* out, size_t outSize) {
  uint32_t nowMs = millis();
  bool muted = (nowMs < alarmState.mutedUntilMs);

  snprintf(out, outSize,
    "{\"rate\":%.1f,\"flow\":%.1f,\"vol\":%.0f,\"pct\":%.0f,\"weight\":%.0f,"
    "\"drops\":%lu,\"infused\":%.1f,\"alarm\":\"%s\",\"prio\":%u,"
    "\"muted\":%s,\"scaleOk\":%s,\"rssi\":%d,\"up\":%lu,"
    "\"bp\":%.0f,\"bpDrop\":%.1f,\"bpCut\":%.0f,\"rr\":%.0f,\"rrCut\":%.0f,"
    "\"temp\":%.1f,\"valveClosed\":%s,\"reason\":\"%s\","
    "\"peds\":%s,\"age\":%.2f,\"baseBp\":%.0f}",
    rate.dropsPerMin,
    rate.mlPerHour,
    bag.remainingMl,
    bag.percentFull,
    bag.grams,
    (unsigned long)rate.totalDrops,
    rate.infusedMl,
    alarmName(alarmState.code),
    (unsigned)alarmState.priority,
    muted ? "true" : "false",
    bag.sensorOk ? "true" : "false",
    sys.wifiConnected ? WiFi.RSSI() : 0,
    (unsigned long)((nowMs - sys.bootMs) / 1000UL),
    vitals.bpEma,
    vitals.bpDropPct,
    getBpCutoff(patient.isPediatric, patient.ageYears),
    vitals.rrEma,
    getRrCutoff(patient.isPediatric, patient.ageYears),
    vitals.tempEma,
    valve.closed ? "true" : "false",
    vitals.lastReason,
    patient.isPediatric ? "true" : "false",
    patient.ageYears,
    patient.baselineBp
  );
}

void pushStatusNow() {
  lastBroadcastMs = millis();
  if (ws.count() == 0) return;

  char payload[512];
  buildStatusJson(payload, sizeof(payload));
  ws.textAll(payload);
}

void broadcastWebSocketUpdate() {
  if (millis() - lastBroadcastMs < WS_BROADCAST_INTERVAL_MS) return;
  pushStatusNow();
}

void serviceWebSocket() {
  uint32_t nowMs = millis();
  if (nowMs - lastWsCleanupMs < WS_CLEANUP_INTERVAL_MS) return;
  lastWsCleanupMs = nowMs;
  ws.cleanupClients();
}

// ==================================================================
// SECTION 7 — Serial Console (Non-Blocking Single-Key Commands)
// ==================================================================

void handleSerialCommands() {
  if (!Serial.available()) return;
  char c = Serial.read();

  switch (c) {
    case 't': tareLoadCell(); break;
    case 'm': muteAlarm(); break;
    case 'x': clampValve("Serial emergency clamp", true); break;
    case 'o': releaseValve(); break;
    case '0': vitals.simPreset = 0; Serial.println(F("[sim] Mode 0: Live ADC pots")); break;
    case '1': vitals.simPreset = 1; Serial.println(F("[sim] Mode 1: Normal vitals")); break;
    case '2': vitals.simPreset = 2; Serial.println(F("[sim] Mode 2: Hypotension (BP 78)")); break;
    case '3': vitals.simPreset = 3; Serial.println(F("[sim] Mode 3: Tachypnea (RR 28)")); break;
    case '4': vitals.simPreset = 4; Serial.println(F("[sim] Mode 4: Fever (38.6 C)")); break;
    case 'v':
      Serial.printf("[vitals] BP=%.1f (drop %.1f%%, cut %.0f)  RR=%.1f (cut %.0f)  T=%.1fC  valve=%s\n",
                    vitals.bpEma, vitals.bpDropPct,
                    getBpCutoff(patient.isPediatric, patient.ageYears),
                    vitals.rrEma, getRrCutoff(patient.isPediatric, patient.ageYears),
                    vitals.tempEma, valve.closed ? "CLAMPED" : "OPEN");
      break;
    case 'c':
      Serial.printf("[cal] raw=%ld  tare=%ld  net=%ld  g=%.1f\n",
                    bag.lastRaw, bag.tareOffset, bag.lastRaw - bag.tareOffset, bag.grams);
      break;
    case 'i':
      Serial.printf("[net] IP: %s  mDNS: http://%s.local\n", sys.ipString, MDNS_HOSTNAME);
      break;
    case 'd':
      Serial.printf("[drop] raw=%d sig=%.0f base=%.0f dev=%.0f\n",
                    drop.lastRaw, drop.signalEma, drop.baselineEma, drop.deviation);
      break;
    case '?':
      Serial.println(F("Keys: v=vitals  x=clamp  o=release  m=mute  t=tare  i=IP  d=drop"));
      Serial.println(F("Sim : 0=live pots  1=normal  2=hypotension  3=tachypnea  4=fever"));
      break;
    default: break;
  }
}

// ==================================================================
// SECTION 8 — setup() and loop()
// ==================================================================

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\nTransfusionGuard + DripOMeter starting..."));
  Serial.println(F("Type '?' for serial commands."));

  sys.bootMs = millis();

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_ALARM_LED, OUTPUT);
  pinMode(PIN_OK_LED, OUTPUT);
  pinMode(PIN_EMITTER_LED, OUTPUT);
  pinMode(PIN_OVERRIDE_BTN, INPUT_PULLUP);

  digitalWrite(PIN_BUZZER, LOW);
  digitalWrite(PIN_ALARM_LED, LOW);
  digitalWrite(PIN_OK_LED, HIGH);
  digitalWrite(PIN_EMITTER_LED, HIGH);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  // Initialize I2C Bus & 16x2 LCD
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
#if ENABLE_LCD
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0); lcd.print("TransfusionGuard");
  lcd.setCursor(0, 1); lcd.print("Initializing... ");
#endif

  // Initialize Pinch Valve Servo (Open on Boot)
  pinchValve.setPeriodHertz(50);
  pinchValve.attach(PIN_SERVO, 500, 2400);
  pinchValve.write(SERVO_ANGLE_OPEN);

  // Initialize Load Cell
  loadCell.begin(PIN_HX711_DOUT, PIN_HX711_SCK);
  delay(400);
  tareLoadCell();

  setupWiFi();
  setupWebServer();

  Serial.println(F("Setup complete. Monitoring & reaction protection active."));
}

void loop() {
  readDropSensor();
  updateDripRate();
  readLoadCell();

  readVitals();
  serviceOverrideButton();

  checkAlarms();
  updateAlarmOutputs();
  updateLcd();

  serviceWiFi();
  serviceWebSocket();
  broadcastWebSocketUpdate();
  handleSerialCommands();
}
