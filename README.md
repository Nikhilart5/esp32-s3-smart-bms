# esp32-s3-smart-bms
ESP32-S3 Smart BMS (Wokwi + Blynk) with dual-core 100 Hz protection relay, static-arena `int8` TinyML gatekeeper, dirty-page OLED UI, 4-state fault FSM, offline queue telemetry, and web analytics dashboard.

## Live Links
- **Live Analytics Dashboard (GitHub Pages):** https://nikhilart5.github.io/esp32-s3-smart-bms/
- **Wokwi Simulation:** [`WOKWI_PROJECT_LINK`](https://wokwi.com/projects/484033294018232321)

---

## Architecture & Modules

| Module | Core / Priority | Key Features |
| :--- | :--- | :--- |
| **`BmsEngine`** | Core 1 / Prio 3 | Compile-time cell scaling (`NUM_CELLS = 4`, scales to `16`), min/max cell tracking, imbalance `mV/s` trend, adaptive SoC/C-rate warning threshold, fault-gated 1-state EKF SoC, SoH & DCL/CCL derating |
| **`SensorGuard` + `RelayController`** | Core 1 / Prio 3 | `100 Hz` `vTaskDelayUntil()` loop (zero `delay()`), hysteresis + debounce, spike rejection vs. sustained jump pass-through, frozen ADC / open-wire range masking, pre-charge & weld/stuck-open checks |
| **`TinyMlGatekeeper`** | Core 1 / Prio 3 | Zero-heap static `1024 B` `int8` MLP arena (`g_mlArena`), 5 classes (`NOMINAL`, `IMB_DRIFT`, `THERMAL`, `SENSOR`, `CRITICAL`), hysteresis + 500 ms debounce on `NOMINAL ↔ IMB_DRIFT`, instant edge on critical faults |
| **`FaultFsm`** | Core 1 / Prio 3 | Table-driven 4-state FSM (`NORMAL`, `DEGRADED`, `FAILSAFE`, `SHUTDOWN`), fault source isolation (`CELL`, `THERM`, `RELAY`, `ADC`, `COMM`), 3× ACK escalation, `1 Hz` structured JSON logs |
| **`DisplayEngine`** | Core 1 / Prio 1 | Dedicated `uiTask` with dirty-page flushing & line-level diffing on SSD1306 OLED (`400 kHz` I2C), 4 auto-rotating pages (`8 s`), instant blinking `! CRITICAL FAULT` override screen |
| **`blynkTask` + `OfflineQueue`** | Core 0 / Prio 1 | Lock-free 1-slot mailbox (`xQueueOverwrite`), 24-slot FIFO offline queue (drops oldest non-critical first), metadata-first `REPLAY → BURST → LIVE` staggered `V0–V20` scheduler |

---

## Hardware Pinout (ESP32-S3)

| Component | ESP32-S3 Pin | Notes |
| :--- | :--- | :--- |
| Cell 1–4 Potentiometers | `GPIO 1, 2, 4, 5` | 12-bit ADC, scaled `0–4.5 V` |
| Pack Current Sensor | `GPIO 6` | `-100 A` to `+100 A` (`+I` = discharge, `-I` = charge) |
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

## Blynk Virtual Pins (`V0–V20`)

| Pin | Function | Range / Type |
| :--- | :--- | :--- |
| `V0–V3` | Cell 1–4 Voltage | `0–5 V` (Double) |
| `V4` | Pack Current | `-100 to 100 A` (Double) |
| `V5` | Max Temperature | `0–100 °C` (Double) |
| `V6 / V7` | SoC / SoH | `0–100 %` (Double) |
| `V8` | FSM, Relay & Weak/Strong Cell | String (`STATE\|RLY\|WxSy`) + dynamic color |
| `V9` | Remote ACK / RESET Button | `0 / 1` (Inbound Integer) |
| `V10` | Composite Risk Score | `0–100` (Integer, 60 s rolling window) |
| `V11` | Imbalance | `0–500 mV` (Double) |
| `V12` | Wi-Fi RSSI | `-100 to 0 dBm` (Integer) |
| `V13` | Offline Queue Depth | `0–24` (Integer) |
| `V14` | Stream Mode | String (`LIVE` / `BURST` / `REPLAY`) |
| `V15` | Analytics Summary | String |
| `V16` | Wi-Fi Health Status | String |
| `V17` | Recent Fault History | String (last 4 fault codes) |
| `V18 / V19` | TinyML Class / Confidence | Integer (`0–4`) / `0–100 %` |
| `V20` | Derating & Isolation | String (`DCL:x\|CCL:y\|ISO:z`) |

---

## Running & Fault Injection

1. Open `diagram.json` and `sketch.ino` in Wokwi with these libraries in `libraries.txt`:
   - `Blynk`
   - `Adafruit SSD1306`
   - `Adafruit GFX Library`
2. Replace `BLYNK_AUTH_TOKEN` in `sketch.ino` with your own Blynk token (never commit live tokens to a public repo).
3. Use the Serial Monitor (`115200` baud) to inject faults (requires `#define SIM_INJECT 1`):
   - `f` freeze ADC · `j` jump · `s` spike · `o` open-wire · `k` stuck-open relay · `d` relay weld
   - `n` network outage · `z` fault storm · `t` temp-sensor fault · `x` clear
   - Always active: `c` ACK · `r` RESET · `p` status · `h` help
4. Open the **Live Analytics Dashboard**, paste your Blynk Auth Token, select your server (`blr1.blynk.cloud` or `blynk.cloud`), and click **Connect**.

---

## Repository Structure

| File | Description |
| :--- | :--- |
| `sketch.ino` | ESP32-S3 dual-core FreeRTOS + static-arena `int8` TinyML firmware |
| `diagram.json` | Wokwi circuit schematic |
| `libraries.txt` | Required Arduino / Wokwi libraries |
| `index.html` | Standalone Blynk web analytics dashboard (GitHub Pages) |
| `serial log.txt` | Raw `115200` baud Serial Monitor JSON telemetry log |
| `verification_log.md` | Structured verification report (Run A 40-fault sweep + Run B `q:24 → 0` drain) |
| `BMS SCREENSHOTS.docx` | 36 visual captures: live dashboard, OLED 4 pages + 9 fault overrides, Wokwi circuit |
| `ASSUMPTIONS.md` | Hardware, Wokwi simulation, and firmware design assumptions |
| `BUG_LOG.md` | Resolved fixes (`BUG-01`–`BUG-05`) and open low/cosmetic edge cases (`BUG-06`–`BUG-10`) |
| `SELF_ATTESTATION.md` | Strictly aligned verification checklist and sign-off |
| `README.md` | Project overview, pinout, Blynk map, and repository guide (this file) |