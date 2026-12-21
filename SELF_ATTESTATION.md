# Self-Attestation Checklist — ESP32-S3 Smart BMS

**Author:** Nikhil TP  
**Date:** December 21, 2026  
**Repository:** https://github.com/Nikhilart5/esp32-s3-smart-bms  
**Live Dashboard:** https://nikhilart5.github.io/esp32-s3-smart-bms/  
**Wokwi Simulation:** https://wokwi.com/projects/484033294018232321  

## 1. Repository & Documentation
- [x] Repository is **Public** and accessible without login or permission approval.
- [x] All source and configuration files included (`sketch.ino`, `diagram.json`, `libraries.txt`, `index.html`).
- [x] Informative `README.md` with architecture summary, pinout, Blynk virtual pins (`V0–V15`), and live links.
- [x] `BUG_LOG.md` included documenting identified issues and verified fixes.
- [x] `ASSUMPTIONS.md` included documenting hardware, simulation, firmware, and data assumptions.
- [x] `SELF_ATTESTATION.md` included (this file).
- [x] Sensitive credentials (`BLYNK_AUTH_TOKEN`, `BLYNK_TEMPLATE_ID`) scrubbed from public code.

## 2. Core Functional Requirements (Tasks 1–6)
- [x] **Task 1 (Modular BMS Engine):** Compile-time `NUM_CELLS` scaling (`4` to `16`), adaptive imbalance threshold, 1-state EKF SoC, SoH & DCL/CCL derating.
- [x] **Task 2 (Non-Blocking Safety & Relay):** `100 Hz` `millis()` loop, hysteresis + debounce, `SensorGuard` spike/jump/freeze/range checks, non-blocking pre-charge & weld/stuck-open detection.
- [x] **Task 3 (Flicker-Free OLED):** Line-level diffing on SSD1306 (`400 kHz` I2C), 4 auto-rotating pages (`3 s`), blinking Fault Override screen.
- [x] **Task 4 (Fault FSM):** Deterministic 4-state FSM (`NORMAL`, `DEGRADED`, `FAILSAFE`, `SHUTDOWN`), fault source isolation, verified recovery dwell, structured JSON logging.
- [x] **Task 5 (Event-Driven Telemetry):** Delta-triggered sends + `30 s` heartbeat, 24-slot FIFO offline queue on Core 0, `LIVE` vs. `REPLAY` mode tagging.
- [x] **Task 6 (Analytics Dashboard):** Blynk `V0–V15` integration, composite risk score (`0–100`), GitHub Pages HTML/SVG dashboard with live trends and fault history table.

## 3. Verification & Testing Evidence
- [x] Baseline operation verified (`NORMAL`, SoC `43.1%`, imbalance `2–6 mV`, `PRECHG → MAIN`).
- [x] Fault-injection scenarios verified via Serial Monitor JSON logs: `ADC_RANGE`, `ADC_JUMP → OC_CRIT`, `ISO_LOW`, `COMM_LOST`, `RELAY_WELD` (`SHUTDOWN` latch + `RESET`), `DTDT_HIGH`.
- [x] Offline queue buffering (`q: 1 → 6`) and FIFO `REPLAY` drain (`q: 6 → 5 → 4`) verified on reconnect.
- [x] All submission URLs tested in an Incognito browser window and confirmed publicly accessible.

**Attestation:** I confirm that the work submitted in this repository is my own completed work, all required documentation and verification logs are included, and all links are publicly accessible for evaluation.