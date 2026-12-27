#pragma once
#include <Arduino.h>
#include "secrets.h"

// PIN for changing settings from the dashboard. Define WEB_PIN in secrets.h.
// An empty PIN disables web settings (emergency clamp and mute still work).
#ifndef WEB_PIN
  #define WEB_PIN ""
#endif
const uint8_t  PIN_MAX_FAILURES = 5;
const uint32_t PIN_LOCKOUT_MS   = 30000UL;
const uint32_t TARE_TIMEOUT_MS  = 3000UL;
const uint8_t  TARE_SAMPLES     = 10;

// ---- Network & mDNS ----------------------------------------------
#define MDNS_HOSTNAME "dripometer"
#define WIFI_RETRY_INTERVAL_MS 10000UL

// ---- Existing DripOMeter Pins (Unchanged) ------------------------
const int PIN_LDR         = 34;  // ADC1 (Wi-Fi safe)
const int PIN_EMITTER_LED = 32;
const int PIN_HX711_DOUT  = 16;
const int PIN_HX711_SCK   = 17;
const int PIN_BUZZER      = 25;
const int PIN_ALARM_LED   = 26;  // Red alarm LED

// ---- Transfusion Safety Pins (No Collisions) ---------------------
const int PIN_BP_POT       = 35; // ADC1 (Wi-Fi safe) - Simulated BP
const int PIN_RR_POT       = 33; // ADC1 (Wi-Fi safe) - Simulated RR
const int PIN_SERVO        = 13; // MG90S / MG996R pinch valve (external 5V 2A + 470-1000uF cap)
const int PIN_OVERRIDE_BTN = 27; // Push button to GND (INPUT_PULLUP) - Manual clamp/release
const int PIN_OK_LED       = 14; // Green status LED
const int PIN_I2C_SDA      = 21; // Shared I2C: 16x2 LCD (0x27), MAX30102 (0x57), MAX30205 (0x48)
const int PIN_I2C_SCL      = 22;

// ---- Local 16x2 I2C LCD ------------------------------------------
#define ENABLE_LCD 1             // Set to 0 if no LCD is attached
const uint8_t  LCD_I2C_ADDR           = 0x27; // Change to 0x3F if your I2C backpack uses 0x3F
const uint8_t  LCD_COLS               = 16;
const uint8_t  LCD_ROWS               = 2;
const uint32_t LCD_UPDATE_INTERVAL_MS = 500UL;

// ---- Servo Pinch Valve Angles ------------------------------------
const int SERVO_ANGLE_OPEN   = 0;
const int SERVO_ANGLE_CLOSED = 90;

// ---- Button Debounce ---------------------------------------------
const uint32_t BTN_DEBOUNCE_MS = 60UL;

// ---- Vital-Sign Filtering & Persistence --------------------------
const uint32_t VITALS_INTERVAL_MS  = 250UL;   // 4 Hz sampling
const float    EMA_ALPHA_BP        = 0.20f;   // 20% new sample, 80% history
const float    EMA_ALPHA_RR        = 0.20f;
const float    EMA_ALPHA_TEMP      = 0.20f;
const uint32_t REACTION_PERSIST_MS = 3000UL;  // Must stay breached 3s to prevent false alarms

// ---- Default Clinical Profile (SpO2 Excluded From Cutoff) --------
const bool  DEFAULT_IS_PEDIATRIC = false;
const float DEFAULT_AGE_YEARS    = 25.0f;
const float DEFAULT_BASELINE_BP  = 120.0f;
const float BP_DROP_CUTOFF_PCT   = 30.0f;     // >= 30% drop from baseline
const float TEMP_FEVER_CUTOFF_C  = 38.0f;     // Acute febrile reaction cutoff
const float TEMP_DEFAULT_C       = 36.6f;     // Placeholder until MAX30205/DS18B20 is wired

// ---- Drop Sensor Config (Existing) -------------------------------
#define DEBUG_DROP_SENSOR 0
const uint32_t LDR_SAMPLE_INTERVAL_US = 2000UL;
const bool     DROP_DARKENS_SENSOR    = true;
const float    EMA_ALPHA_SIGNAL       = 0.30f;
const float    EMA_ALPHA_BASELINE     = 0.0015f;
const int      DROP_ENTER_THRESHOLD   = 150;
const int      DROP_EXIT_THRESHOLD    = 70;
const uint32_t DROP_MIN_DURATION_US   = 3000UL;
const uint32_t DROP_MAX_DURATION_US   = 200000UL;
const uint32_t DROP_MIN_INTERVAL_MS   = 60UL;
const float    DROPS_PER_ML           = 20.0f;

// ---- Load Cell Config (Existing) ---------------------------------
const float    BAG_NOMINAL_VOLUME_ML       = 500.0f;
const float    LOADCELL_CALIBRATION_FACTOR = 420.0f;
const float    TARE_HARDWARE_WEIGHT_G      = 35.0f;
const uint32_t LOADCELL_INTERVAL_MS        = 100UL;
const float    EMA_ALPHA_WEIGHT            = 0.10f;
const uint32_t LOADCELL_TIMEOUT_MS         = 5000UL;

// ---- Flow Alarms & WebSocket Timing (Existing) -------------------
const float    RATE_MIN_DROPS_PER_MIN   = 10.0f;
const float    RATE_MAX_DROPS_PER_MIN   = 60.0f;
const uint32_t NO_FLOW_TIMEOUT_MS       = 15000UL;
const uint32_t RATE_ALARM_PERSIST_MS    = 10000UL;
const float    LOW_VOLUME_THRESHOLD_ML  = 50.0f;
const uint32_t STARTUP_GRACE_MS         = 30000UL;
const uint32_t ALARM_MUTE_DURATION_MS   = 120000UL;
const uint32_t WS_BROADCAST_INTERVAL_MS = 1000UL;
const uint32_t WS_CLEANUP_INTERVAL_MS   = 2000UL;
