# Assumptions Document — ESP32-S3 Smart BMS

## 1. Hardware & Simulation Environment
- **Platform:** All hardware sensing, actuation, and fault injection are simulated in **Wokwi** using an **ESP32-S3 DevKitC-1** rather than physical high-voltage Li-ion cells.
- **Sensor Emulation:**
  - Cell voltages (`C1–C4`, `GPIO 1, 2, 4, 5`) are modeled via 12-bit ADC slide potentiometers scaled to `0–4.5 V`.
  - Pack current (`GPIO 6`) is mapped bi-directionally from `-100 A` to `+100 A` (`+I` = discharge, `-I` = charge).
  - Cell/module temperatures (`GPIO 7, 8`) use NTC thermistors modeled with Beta `3950`.
  - HV isolation (`GPIO 9`) is modeled from `0–1000 Ω/V` with an ISO 6469 trip threshold of `100 Ω/V`.
- **Contactor / Relay Feedback:** `GPIO 38` drives the relay coil; `GPIO 41` (`INPUT_PULLDOWN`) reads hardware feedback (`COM → 3V3`, `NO → GPIO 41`). Pre-charge RC bus voltage rise is simulated in software (`τ = 0.3 s`, `95%` within `~0.9 s`, timeout `2500 ms`).

## 2. Firmware & Control Assumptions
- **Cell Count Scaling:** Firmware defaults to `#define NUM_CELLS 4` (4S pack) and assumes identical cell chemistry and nominal capacity (`50 Ah`) across series cells when scaling up to `16S`. In Wokwi simulation, extra virtual channels beyond 4 reuse `C1` rather than independent physical ADCs.
- **Deterministic Dual-Core Timing:** Core 1 runs `edgeTask` (Priority 3) at `100 Hz` (`10 ms` `vTaskDelayUntil()` loop, zero `delay()`) and `uiTask` (Priority 1) for SSD1306 OLED updates. Core 0 runs `blynkTask` (Priority 1) for Wi-Fi, Blynk, and offline replay.
- **Fault Recovery:** Automatic recovery (`5000 ms` continuous dwell) applies only to `DEGRADED`. `FAILSAFE` requires operator `ACK` + `1000 ms` verified clear state (3 failed retries escalate to `SHUTDOWN`). `SHUTDOWN` (`RELAY_WELD` or escalation) requires a `1 s` `RESET` hold (`GPIO 47` or Blynk `V9`).
- **Telemetry, Staggered Pins & Risk Window:**
  - Offline queue holds `24` FIFO events (`QUEUE_CAP = 24`). Reconnect replays metadata (`V14="REPLAY"`, `V13=qDepth`) first, followed by a full 20-pin live `BURST` sync and paced drain (`~0.77 msg/s` observed in Run B: `24 → 0` in `31 s`).
  - Serial JSON fields (`ev`, `fault`, `out`) come from a rate-limited FIFO while `state`, `rly`, and `ml` are live. Blynk virtual pins (`V0–V20`) update on a staggered schedule to prevent rate-limiting.
  - Composite risk score (`V10`) uses a **60-second rolling window**, so elevated risk persists briefly after `NORMAL` recovery.
- **Simulation Limitations:**
  - Wokwi cell potentiometers do not sag under load, so holding steady `+I` causes minor EKF SoC upward drift until equilibrium.
  - Current `ADC_RANGE` (`±110 A`) cannot be tripped via Wokwi sliders (`-100..+100 A`).
  - `SIM_INJECT` must be set to `0` before flashing physical battery hardware.

## 3. Data & Security Assumptions
- **No External Static Dataset:** All telemetry and validation data are generated live by the Wokwi simulation (or physical sensors) and exported as `1 Hz` JSON serial logs.
- **Credentials:** Public repository code uses placeholder Blynk credentials (`TMPLxxxxxxx`, `YourToken`); evaluators running their own dashboard must supply their own Blynk token.