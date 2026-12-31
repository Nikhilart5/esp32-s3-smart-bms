# Self-Attestation Checklist — ESP32-S3 Smart BMS

**Author:** Nikhil TP  
**Date:** December 31, 2026  
**Repository:** https://github.com/Nikhilart5/esp32-s3-smart-bms  
**Live Dashboard:** https://nikhilart5.github.io/esp32-s3-smart-bms/  
**Wokwi Simulation:** https://wokwi.com/projects/484033294018232321  

## 1. Repository & Documentation
- [x] All documentation files included (`README.md`, `ASSUMPTIONS.md`, `BUG_LOG.md`, `verification_log.md`, `SELF_ATTESTATION.md`).
- [x] Visual evidence included (`BMS SCREENSHOTS.docx`, 36 captures with Blynk auth token masked).
- [x] `BUG_LOG.md` updated with resolved fixes (`BUG-01`–`BUG-05`) and open low/cosmetic items (`BUG-06`–`BUG-10`).
- [x] `ASSUMPTIONS.md` discloses simulation boundaries (`>4S` scaling reuses `C1`, staggered pins, 60 s risk window, `SIM_INJECT` guard).
- [x] Sensitive credentials (`BLYNK_AUTH_TOKEN`, `BLYNK_TEMPLATE_ID`) scrubbed from public code.

## 2. Verified Functional Evidence (Runs A & B + Screenshots)
- [x] **Boot & Timing (Run A):** Clean boot banner (`arena_B: 1024`), `OPEN → CLOSED` precharge, **0 WDT resets**, `max_gap_ms: 11 ms` steady (`21 ms` peak post-reconnect).
- [x] **Applied Fixes (Run A):** CLI `h`/`p`, `TEMP_SENS` isolation (`t=278103–279103`), open-wire cascade mask `'o'` (`t=227063–234073`), and same-tick ML sync on `ADC_FROZEN` (`t=190043`).
- [x] **Safety & Fault FSM (Runs A & B):** All **40** `FAULT_SET` events fired and recovered cleanly — including `OV_WARN`/`OV_CRIT` (`t=54031–55031` + OLED), `UV_WARN`/`UV_CRIT`, `OC_CRIT (±100 A)`, `ISO_LOW`, `DTDT_HIGH`, `OT_WARN`/`OT_CRIT`, cold derating (`ccl:0, dcl:100`), `RELAY_STUCK`, `RELAY_WELD`, `RESET` `BLOCKED`/`CLEARED`, and 3× `ACK` escalation to `SHUTDOWN`.
- [x] **Outage, Saturation & Replay Drain (Run B + OLED):** `COMM_LOST` at `~11 s`, `q` saturated at **`24/24` for `35 s`** across 27+ events, offline `OV_CRIT` recovery (`VERIFYING → DEGRADED → PRECHG → CLOSED`), full **`24 → 0` drain in `31 s`** (`~0.77 msg/s`), and OLED Page 4 sequence **`OFFLINE → REPLAY → BURST → LIVE`** (`3/24 → 0/24`).
- [x] **OLED HMI & Actuators (`BMS SCREENSHOTS.docx`):** All 4 pages (`STATUS`, `CELLS`, `THERMAL & LIMITS`, `TELEMETRY & ML`), Wi-Fi icons, `! CRITICAL FAULT` blink override across 9 faults, `SW_CAN` (`CAN loss`), `OK`/`WARN`/`FAULT`/`PRECHG`/`MAIN`/`FAN` LEDs, and buzzer.
- [x] **Live Web Dashboard (`BMS SCREENSHOTS.docx`):** Connected to `blr1.blynk.cloud` with `V0–V20` populated, `V8` badges, `V9` button, `V14` `BURST`/`LIVE`, 60-sample SVG chart, and transition history table.

## 3. Pending Spot Checks (Not Yet Captured in Logs/Screenshots)
- [ ] Run `'p'` (`STATUS`) during/after `q:24` saturation to record numeric `dropped > 0`.
- [ ] `#7 UT_CHG` (`T < 0 °C`, `I < -0.5 A`), `#9` spike `'s'` (`noise_rej` +3), `#24` physical `SW_WELD`, `#27` remaining `IGNORED` guards.
- [ ] OLED Page 2 active `*` cell-balancing indicator screenshot.
- [ ] `#37` pre-hardware compile check with `#define SIM_INJECT 0`.

**Attestation:** I confirm that the work submitted in this repository is my own completed work, every checked item above is directly supported by the attached Serial logs (`verification_log.md`) and screenshots (`BMS SCREENSHOTS.docx`), and remaining minor spot checks are explicitly listed.
