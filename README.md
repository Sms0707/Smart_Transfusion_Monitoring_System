# TransfusionGuard — Smart Automated Transfusion & Infusion Safety System

An ESP32-based closed-loop infusion and transfusion safety monitor that combines optical drip-rate tracking, load-cell fluid monitoring, vital-sign threshold logic (**vitals are currently simulated**), and an automated external mechanical pinch valve to halt flow during acute adverse reactions (such as anaphylaxis or acute febrile reactions).

> **Disclaimer:** Student engineering prototype built for academic coursework (Multidisciplinary Project). **Not a certified medical device** and must not be used on patients or with real blood products. Test exclusively with water or saline.

---
Check out the sample web page: https://smarttransfusionmonitoringsystem.vercel.app/
## Key Features

* **Closed-Loop Reaction Cutoff:** Automatically clamps the IV tubing via a high-torque servo pinch valve when blood pressure (BP), respiratory rate (RR), or temperature breaches clinical safety thresholds.
* **Adult & Pediatric Profiles:** Live-configurable patient profile (Adult vs. Pediatric, exact age in years, and baseline systolic BP) directly from the bedside web dashboard.
* **SpO₂ Deliberately Excluded from Auto-Cutoff:** Prevents nuisance false-positive stops in patients with pre-existing chronic pulmonary conditions.
* **Software Noise Filtering (Zero Extra Analog Soldering):** Uses Exponential Moving Average (EMA) smoothing plus a **3-second breach persistence window** to reject momentary sensor spikes ("false downs") without needing analog RC filter hardware.
* **Latched Cutoff & Manual Override:** Once clamped, the valve stays latched shut even if readings fluctuate back, until staff press the physical override button (`GPIO 27`). The latch is saved to flash, so a reset or brownout restarts clamped. The dashboard cannot release it. Note: an unpowered servo does not hold force, so total power loss is not covered without a spring-closed mechanism.
* **Non-Invasive Sterile Occlusion:** External cam-lever pinch valve flattens standard PVC IV tubing from the outside—zero fluid contact.
* **Offline-First Bedside Dashboard:** Single-file HTML/CSS/JS monitor (`index.html`) served directly from ESP32 `LittleFS` over WebSockets (`/ws`) with HTTP `/status` polling fallback and zero external CDN dependencies.

---

## System Architecture

```text
┌────────────────────────┐     ┌──────────────────────────────────┐     ┌───────────────────────────────┐
│   1. SENSING LAYER     │────▶│       2. PROCESSING LAYER        │────▶│  3. ACTUATION & MECHANICAL    │
│ • BP / RR Inputs (ADC1)│     │            (ESP32)               │     │ • MG996R / MG90S Servo Valve  │
│ • LDR Optical Drip     │     │ • Dual-EMA Drop Baseline Filter  │     │ • External PVC Pinch Clamp    │
│ • HX711 1kg Load Cell  │     │ • Vital EMA (α = 0.20) + 3s Hold │     │ • Hardware Override Button    │
│ • I2C Vitals Bus*      │     │ • Adult / Pediatric Cutoff Logic │     └───────────────────────────────┘
└────────────────────────┘     │ • Non-Blocking Multi-Rate Loop   │     ┌───────────────────────────────┐
                               └────────────────┬─────────────────┘────▶│  4. ALERT & COMMUNICATION     │
                                                │                       │ • 16×2 I2C Bedside LCD        │
                                                └──────────────────────▶│ • Priority Buzzer & LEDs      │
                                                                        │ • Offline WebSocket Dashboard │
                                                                        └───────────────────────────────┘
*Ready for drop-in I2C sensors: MAX30102 (0x57), MAX30205 (0x48), MPU6050 (0x68).
```

---

## Clinical Cutoff Logic

All vital signs are smoothed with an Exponential Moving Average before threshold comparison:

$$\text{EMA}_t = \alpha \cdot x_t + (1 - \alpha) \cdot \text{EMA}_{t-1} \quad (\alpha = 0.20)$$

A smoothed reading must remain outside safe bounds continuously for **3,000 ms** (`REACTION_PERSIST_MS`) before latching the pinch valve closed.

### Blood Pressure (Systolic Hypotension)
Triggers if **either** the absolute cutoff is breached **or** BP drops **$\ge 30\%$** from the patient's configured baseline:

| Patient Group | Absolute BP Cutoff | Relative Drop Cutoff |
| :--- | :--- | :--- |
| **Adult / Age $\ge 11$ yr** | $< 90\text{ mmHg}$ | $\ge 30\%$ drop from baseline |
| **Pediatric ($1\text{–}10\text{ yr}$)** | $< 70 + (2 \times \text{age in years})\text{ mmHg}$ | $\ge 30\%$ drop from baseline |
| **Infant ($< 1\text{ yr}$)** | $< 70\text{ mmHg}$ | $\ge 30\%$ drop from baseline |

### Respiratory Rate (Tachypnea) & Temperature

| Parameter | Patient Group | Cutoff Trigger |
| :--- | :--- | :--- |
| **Respiratory Rate** | Adult | $> 20\text{ bpm}$ |
| **Respiratory Rate** | Pediatric ($\ge 5\text{ yr}$) | $\ge 30\text{ bpm}$ |
| **Respiratory Rate** | Pediatric ($1\text{–}5\text{ yr}$) | $\ge 40\text{ bpm}$ |
| **Respiratory Rate** | Infant ($2\text{–}12\text{ mo}$) | $\ge 50\text{ bpm}$ |
| **Respiratory Rate** | Infant ($< 2\text{ mo}$) | $\ge 60\text{ bpm}$ |
| **Temperature** | All Patients | $\ge 38.0\,^\circ\text{C}$ |

---

## Non-Blocking Polling & Sampling Rates

The firmware uses `millis()` / `micros()` scheduling rather than blocking `delay()` calls so fast optical drops and manual emergency presses are never missed:

| Subsystem | Interval | Frequency | Config / Function |
| :--- | :--- | :--- | :--- |
| **LDR Optical Drop Sensor** | `2 ms` (`2000 µs`) | `500 Hz` | `LDR_SAMPLE_INTERVAL_US` |
| **Manual Override Button** | Continuous (`60 ms` debounce) | Sub-ms | `BTN_DEBOUNCE_MS` |
| **HX711 Load Cell** | `100 ms` | `10 Hz` | `LOADCELL_INTERVAL_MS` |
| **Alarm Evaluator** | `100 ms` | `10 Hz` | `checkAlarms()` |
| **Drip Rate Calculator** | `200 ms` | `5 Hz` | `updateDripRate()` |
| **Vitals (BP, RR, Temp)** | `250 ms` | `4 Hz` | `VITALS_INTERVAL_MS` |
| **16×2 I2C LCD Refresh** | `500 ms` | `2 Hz` | `LCD_UPDATE_INTERVAL_MS` |
| **WebSocket Telemetry Push** | `1000 ms` *(+ instant on alarm)* | `1 Hz` | `WS_BROADCAST_INTERVAL_MS` |

---

## Hardware Pinout (ESP32 DevKit)

All analog inputs are placed strictly on **ADC1** (`GPIO 33, 34, 35`) because ESP32 ADC2 channels cannot be used while Wi-Fi is active. Boot-strapping pin `GPIO 12` is intentionally avoided.

| Component | Signal / Protocol | ESP32 GPIO | Power / Notes |
| :--- | :--- | :---: | :--- |
| **LDR Drop Sensor** | Analog (ADC1) | `GPIO 34` | Dual-EMA baseline tracking (`DROP_ENTER=150`, `EXIT=70`) |
| **Emitter Green LED** | Digital Output | `GPIO 32` | Use `220–470 Ω` series resistor across drip chamber |
| **BP Potentiometer** *(sim)* | Analog (ADC1) | `GPIO 35` | `3.3V` / `GND`; Wi-Fi safe |
| **RR Potentiometer** *(sim)* | Analog (ADC1) | `GPIO 33` | `3.3V` / `GND`; Wi-Fi safe |
| **HX711 Load Cell Amp** | 2-Wire Digital | `GPIO 16` (DOUT), `GPIO 17` (SCK) | `3.3V` / `5V`; 1 kg load cell |
| **Pinch Valve Servo** | PWM (`50 Hz`) | `GPIO 13` | **Separate `5V 2A` supply + `470–1000 µF` cap**; share `GND` with ESP32 |
| **Override / Reset Button** | Digital (`INPUT_PULLUP`) | `GPIO 27` | Connects `GPIO 27` to `GND` when pressed |
| **Buzzer** | Digital Output | `GPIO 25` | Active-HIGH alarm pattern |
| **Red Alarm LED** | Digital Output | `GPIO 26` | `220–470 Ω` resistor; also blinks last IP octet on Wi-Fi connect |
| **Green OK LED** | Digital Output | `GPIO 14` | `220–470 Ω` resistor |
| **16×2 I2C LCD** | I2C (`0x27` / `0x3F`) | `GPIO 21` (SDA), `GPIO 22` (SCL) | Shared I2C bus |
| **Future I2C Sensors** | I2C (`0x57`, `0x48`, `0x68`) | `GPIO 21` (SDA), `GPIO 22` (SCL) | `MAX30102`, `MAX30205`, `MPU6050` — no address clashes |

---

## Mechanical Pinch Valve CAD Specs

Designed around standard medical PVC IV tubing (`4.1 mm` OD, `3.0 mm` ID, `0.55 mm` wall thickness):

* **Closed Pinch Gap:** `0.9 – 1.0 mm` at $90^\circ$ servo angle (fully occludes `1.1 mm` compressed double-wall PVC without stalling the servo).
* **Lever Arm Length:** `15 – 20 mm` from servo spline.
* **Tubing Routing Channel:** `4.5 mm` deep to keep the tube centered under the cam.
* **Anti-Shear Geometry:** Flat contact face $\ge 8\text{ mm}$ wide with $\ge 2\text{ mm}$ edge fillets on both the lever head and backing wall.
* **3D Print Settings:** `80–100%` infill (PLA/PETG) for the lever arm to resist compressive load.

---

## Repository Structure

```text
.
├── .gitignore
├── README.md
└── TransfusionGuard/
    ├── TransfusionGuard.ino      # Main ESP32 firmware (vitals, EMA, flow, scale, WS server)
    ├── config.h                  # Pinout, sampling rates, EMA constants, clinical thresholds
    ├── secrets.h.example         # Template for Wi-Fi credentials (copy to secrets.h locally)
    └── data/
        └── index.html            # Self-contained offline bedside monitor dashboard
```

---

## Setup & Flashing (Arduino IDE 2.x)

### 1. Install Required Libraries
Install via **Arduino IDE → Library Manager**:
* `ESPAsyncWebServer` *(by ESP32Async)*
* `AsyncTCP` *(by ESP32Async)*
* `HX711` *(by Bogdan Necula)*
* `ESP32Servo` *(by Kevin Harrington)*
* `LiquidCrystal I2C` *(by Frank de Brabander)*

### 2. Configure Local Wi-Fi Credentials
`secrets.h` is gitignored so Wi-Fi passwords are never pushed to GitHub. Create it locally from the template:

```bash
cp TransfusionGuard/secrets.h.example TransfusionGuard/secrets.h
```

Edit `TransfusionGuard/secrets.h` with your Wi-Fi SSID and password, and set `WEB_PIN` to protect profile, tare and reset changes (empty disables them). The PIN travels over plain HTTP, so use a trusted network.

The scale zero is saved. On first boot the hook must be empty; afterwards use **Zero scale** or serial `t`, also with the hook empty.

### 3. Flash Firmware & LittleFS Dashboard
1. Open `TransfusionGuard/TransfusionGuard.ino` in Arduino IDE, select your **ESP32 Dev Module** board and COM port, and click **Upload**.
2. Upload the `data/` folder to **LittleFS** (using the `arduino-littlefs-upload` `.vsix` plugin via `Ctrl + Shift + P` → `Upload LittleFS to Pico/ESP8266/ESP32`).
3. Open **Serial Monitor** at `115200` baud to see the assigned IP address, then open `http://<ESP32_IP>` or `http://dripometer.local` in any browser on the same network.

---

## Serial Monitor & Demo Commands (`115200` baud)

You can test the full EMA filter, 3-second persistence window, latched clamp, and dashboard alarms even without turning potentiometers:

| Key | Action |
| :---: | :--- |
| `0` | Switch back to live ADC1 potentiometers (`GPIO 35` BP, `GPIO 33` RR) |
| `1` | Simulate **Normal vitals** (`BP 120`, `RR 14`, `Temp 36.6 °C`) |
| `2` | Simulate **Hypotension / Anaphylaxis** (`BP 78 mmHg` → clamps after 3 s) |
| `3` | Simulate **Tachypnea** (`RR 28 bpm` → clamps after 3 s) |
| `4` | Simulate **Acute Febrile Spike** (`38.6 °C` → clamps after 3 s) |
| `x` / `o` | Manually **clamp** (`x`) or **release** (`o`) the pinch valve |
| `v` | Print current EMA vitals, active cutoffs, and valve state |
| `d` | Print live LDR drop sensor raw, signal EMA, baseline EMA, and deviation |
| `t` / `c` | Tare HX711 scale (`t`) or print calibration values (`c`) |
| `m` / `i` | Mute buzzer for 2 min (`m`) or print IP / mDNS info (`i`) |
| `?` | Show command help menu |

---

## Estimated Hardware Budget

| Category | Components | Approx. Cost (INR) |
| :--- | :--- | :---: |
| **Controller & Display** | ESP32 DevKit + 16×2 I2C LCD (or 0.96" OLED) | ₹500 – ₹700 |
| **Sensors** | MAX30102, Temperature sensor (`MAX30205`/`MLX90614`/`DS18B20`), LDR, HX711 + 1 kg load cell, potentiometers | ₹1,400 – ₹2,300 |
| **Actuation & Enclosure** | MG996R / MG90S metal-gear servo + 3D-printed pinch valve housing | ₹700 – ₹900 |
| **Power & Misc.** | 5V 2A/3A servo supply, 470–1000 µF cap, buzzer, LEDs, resistors, IV tubing & saline bag | ₹400 – ₹600 |
| **Total** | | **₹3,000 – ₹4,500** |

---

## Roadmap

- [x] Non-blocking ESP32 firmware with dual-EMA drop detection & HX711 weight tracking
- [x] Adult & Pediatric clinical cutoff logic with EMA vital filtering and 3-second false-alarm protection
- [x] Latched servo cutoff, physical override button, and 16×2 I2C LCD readout
- [x] Offline WebSocket bedside dashboard with live profile editing
- [ ] Wire and integrate physical `MAX30102` (HR) and `MAX30205` / `DS18B20` (Temp) drivers into `readVitals()`
- [ ] Print and torque-test 3D-printed pinch valve enclosure on water-filled PVC IV tubing
- [ ] Add optional remote alert webhook (Telegram / MQTT) when lab internet is available

---

## Validation (fill in with measured results)

Test with water or saline only.

| Test | Method | Result |
| :--- | :--- | :--- |
| Drop counting accuracy | Count 100 drops by eye vs. dashboard | |
| Scale error | Known weights: 100 g, 250 g, 500 g | |
| Clamp response time | Select preset `2`, time until valve closes | |
| Occlusion | Clamp for 5 min, check for any drip | |
| Restart while clamped | Clamp, power-cycle, confirm it stays clamped | |
