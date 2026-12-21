# esp32-s3-smart-bms
ESP32-S3 Smart BMS (Wokwi + Blynk) with 100 Hz protection relay, flicker-free OLED, 4-state fault FSM, offline queue telemetry, and web analytics dashboard.
# ESP32-S3 Smart Battery Management System (BMS)

A dual-core, deterministic **4S Li-ion Smart BMS** built on the **ESP32-S3 DevKitC-1** for Wokwi simulation with live **Blynk Cloud** telemetry and a standalone **Web Analytics Dashboard**.

## Live Links
- **Live Analytics Dashboard (GitHub Pages):** https://nikhilart5.github.io/esp32-s3-smart-bms/
- **Wokwi Simulation:** [`PASTE_YOUR_WOKWI_SHARE_LINK_HERE`](https://wokwi.com/projects/484033294018232321)

---

## Architecture & Tasks Implemented

| Task | Module | Key Features |
| :--- | :--- | :--- |
| **1. Modular BMS Engine** | `BmsEngine` | Compile-time cell scaling (`NUM_CELLS = 4`, scales to `16`), min/max cell tracking, imbalance `mV/s` trend, adaptive SoC/C-rate warning threshold, 1-state EKF SoC, SoH & DCL/CCL derating |
| **2. Non-Blocking Safety** | `SensorGuard` + `RelayController` | 100 Hz `millis()` loop (zero `delay()`), hysteresis + separate trip/release debounce, spike rejection vs. sustained jump pass-through, frozen ADC / range detection, pre-charge & weld/stuck-open checks |
| **3. Flicker-Free Display** | `DisplayEngine` | Line-level diffing on SSD1306 OLED (`400 kHz` I2C), 4 auto-rotating pages (`3 s` interval), instant blinking Fault Override screen |
| **4. Fault State Machine** | `FaultFsm` | Deterministic 4-state FSM (`NORMAL`, `DEGRADED`, `FAILSAFE`, `SHUTDOWN`), fault source isolation (`CELL`, `THERM`, `RELAY`, `ADC`, `COMM`), verified recovery dwell, structured JSON logs |
| **5. Event-Driven Telemetry** | Core 0 + `OfflineQueue` | Delta-triggered sends + `30 s` heartbeat, 24-slot FIFO offline queue (drops oldest non-critical first), RSSI monitoring, `LIVE` vs. `REPLAY` replay mode |
| **6. Enterprise Analytics** | `index.html` + Blynk | Composite risk score (`0–100`), color-coded severity badges, maintenance recommendations (`V15`), inline SVG trend chart (60 samples), timestamped State & Fault History table |

---

## Hardware Pinout (ESP32-S3)

| Component | ESP32-S3 Pin | Notes |
| :--- | :--- | :--- |
| Cell 1–4 Potentiometers | `GPIO 1, 2, 4, 5` | 12-bit ADC, scaled `0–4.5 V` |
| Pack Current Sensor | `GPIO 6` | `-100 A` to `+100 A` |
| NTC Thermistors (T1, T2) | `GPIO 7, 8` | Beta `3950`, `dT/dt` at 1 Hz |
| HV Isolation Monitor | `GPIO 9` | `0–1000 Ω/V` (threshold `100 Ω/V`) |
| Status LEDs (`OK`, `WARN`, `FAULT`) | `GPIO 10, 11, 12` | Mapped to FSM state |
| Buzzer / Cooling Fan (PWM) | `GPIO 13, 14` | Non-blocking alarm / `35 °C` on, `32 °C` off |
| Pre-charge / Main Contactor LEDs | `GPIO 15, 16` | Sequencing indicators |
| Relay Module (`IN` / `FB`) | `GPIO 38 / 41` | `COM → 3V3`, `NO → GPIO 41` (`INPUT_PULLDOWN`) |
| SSD1306 OLED (`0x3C`) | `SDA 17, SCL 18` | `400 kHz` I2C |
| Next Page / Reset (`ACK` / `1s RESET`) | `GPIO 21, 47` | `INPUT_PULLUP` |
| Weld Fault / CAN Loss Switches | `GPIO 39, 40` | Active-LOW fault injection |

---

## Blynk Virtual Pins

| Pin | Function | Range / Type |
| :--- | :--- | :--- |
| `V0–V3` | Cell 1–4 Voltage | `0–5 V` (Double) |
| `V4` | Pack Current | `-100 to 100 A` (Double) |
| `V5` | Max Temperature | `0–100 °C` (Double) |
| `V6 / V7` | SoC / SoH | `0–100 %` (Double) |
| `V8` | FSM & Relay State | String (`STATE \| RELAY`) |
| `V9` | Remote Reset | `0 / 1` (Integer) |
| `V10` | Composite Risk Score | `0–100` (Integer) |
| `V11` | Imbalance | `0–500 mV` (Double) |
| `V12` | Wi-Fi RSSI | `-100 to 0 dBm` (Integer) |
| `V13` | Offline Queue Depth | `0–24` (Integer) |
| `V14` | Stream Mode | String (`LIVE` / `REPLAY`) |
| `V15` | Analytics Summary | String |

---

## Running & Fault Injection

1. Open `diagram.json` and `sketch.ino` in Wokwi with these libraries in `libraries.txt`:
   - `Blynk`
   - `Adafruit SSD1306`
   - `Adafruit GFX Library`
2. Replace `BLYNK_AUTH_TOKEN` in `sketch.ino` with your own Blynk token (never commit live tokens to a public repo).
3. Use the Serial Monitor (`115200` baud) to inject faults:
   - `f` freeze ADC · `j` jump · `s` spike · `o` open-wire · `k` stuck-open relay · `d` relay weld
   - `n` network outage · `z` fault storm · `x` clear · `c` ACK · `r` RESET · `p` status
4. Open the **Live Analytics Dashboard**, paste your Blynk Auth Token, select your server (`blr1.blynk.cloud` or `blynk.cloud`), and click **Connect**.

---

## Repository Structure
- `sketch.ino` — ESP32-S3 v3 unified 6-task firmware
- `diagram.json` — Wokwi circuit schematic
- `libraries.txt` — Required Arduino/Wokwi libraries
- `index.html` — Standalone Blynk web analytics dashboard (GitHub Pages)
