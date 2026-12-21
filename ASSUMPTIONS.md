# Assumptions Document — ESP32-S3 Smart BMS

## 1. Hardware & Simulation Environment
- **Platform:** All hardware sensing, actuation, and fault injection are simulated in **Wokwi** using an **ESP32-S3 DevKitC-1** rather than physical high-voltage Li-ion cells.
- **Sensor Emulation:**
  - Cell voltages (`C1–C4`, `GPIO 1, 2, 4, 5`) are modeled via 12-bit ADC slide potentiometers scaled to `0–4.5 V`.
  - Pack current (`GPIO 6`) is mapped bi-directionally from `-100 A` to `+100 A`.
  - Cell/module temperatures (`GPIO 7, 8`) use NTC thermistors modeled with Beta `3950`.
  - HV isolation (`GPIO 9`) is modeled from `0–1000 Ω/V` with an ISO 6469 trip threshold of `100 Ω/V`.
- **Contactor / Relay Feedback:** `GPIO 38` drives the relay coil; `GPIO 41` (`INPUT_PULLDOWN`) reads hardware feedback (`COM → 3V3`, `NO → GPIO 41`). Pre-charge RC bus voltage rise is simulated in software (`95%` within `2500 ms`).

## 2. Firmware & Control Assumptions
- **Cell Count Scaling:** Firmware defaults to `#define NUM_CELLS 4` (4S pack) and assumes identical cell chemistry and nominal capacity across series cells when scaling up to `16S`.
- **Deterministic Timing:** Core 1 assumes a `100 Hz` (`10 ms`) non-blocking loop using `millis()` delta timers with zero `delay()` calls.
- **Fault Recovery:** Automatic recovery (`3000 ms` continuous dwell) applies only to `DEGRADED`. `FAILSAFE` requires operator `ACK` + `1500 ms` verified clear state, and `SHUTDOWN` (`RELAY_WELD`) requires a `1 s` `RESET` hold (`GPIO 47` or Blynk `V9`).
- **Telemetry & Time:** Offline queue holds `24` FIFO events (`QUEUE_CAP = 24`). Packets older than `1.5 s` upon reconnect are tagged `REPLAY` instead of `LIVE`.

## 3. Data & Security Assumptions
- **No External Static Dataset:** This project is a real-time embedded control system. All telemetry and validation data are generated live by the Wokwi simulation and exported as JSON serial logs.
- **Credentials:** Public repository code uses placeholder Blynk credentials (`TMPLxxxxxxx`, `YourToken`); evaluators running their own dashboard must supply their own Blynk token.