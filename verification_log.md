# Verification Log — ESP32-S3 Smart BMS

**Author:** Nikhil TP

**Date:** December 31, 2026

**Firmware:** ESP32-S3 Dual-Core FreeRTOS + Static-Arena `int8` TinyML + Blynk (`V0–V20`)

**Repository:** https://github.com/Nikhilart5/esp32-s3-smart-bms

**Visual Evidence:** `BMS SCREENSHOTS.docx` (36 captures: 4 live web dashboard views, 24 OLED views, 8 full-circuit Wokwi views)

---

## 1. Run Summary

### Run A — Full 40-Fault Functional & Timing Sweep (`t = 1–333 s`)

| Metric | Result |
| :--- | :--- |
| **Boot Banner** | `{"ev":"BOOT","mcu":"ESP32-S3","cells":4,"arena_B":1024}` |
| **Total Faults Triggered** | **40** (`faults:40`), all fired and recovered cleanly |
| **Watchdog / Crashes** | **0** WDT resets |
| **Loop Jitter (`max_gap_ms`)** | **`11 ms`** steady · **`21 ms`** peak post-reconnect |
| **Noise Spikes Rejected** | `424` (`noise_rej:424`) |
| **Final Status Snapshot** | `state:"NORMAL"`, `relay:"CLOSED"`, `ml:"NOMINAL(96%)"`, `q:0` |

### Run B — Network Outage (`'n'`), Fault Storm (`'z'`), Saturation & Replay Drain (`t = 1–113 s`)

| Phase | Timestamp (`ms`) | Key Evidence |
| :--- | :--- | :--- |
| **Boot & precharge** | `1001–12001` | `OPEN → CLOSED` by `t=2001`; `wifi:1` (`t=2001`), `rssi:-45` (`t=4001`), `blynk:1` (`t=8001`); boot queue drained `q: 3 → 0` (`t=12001`). |
| **Outage `'n'` + `COMM_LOST`** | `13010–24011` | `wifi:0, blynk:0, rssi:-100` (`t=13010`); first queued item `q:1` (`t=15011`); `COMM_LOST` fired at `t=24011` (`~11.0 s`). |
| **Storm `'z'` fills queue** | `20011–43021` | `ADC_JUMP` toggled (`DEGRADED`, `risk` `41 → 70`); `q` rose **`1 → 24`** in **`28.0 s`**, saturating at `t=43021`. |
| **Saturation (`q:24`) + offline `OV_CRIT`** | `43021–77031` | Held at **`q:24` for `35.0 s`** across **27 logged `ev` events** (plus skipped FIFO entries, `ev_rem` up to `4`). Storm jumps (`imb_mV: 512–527 mV`) tripped **`OV_WARN` (`t=54031`) → `OV_CRIT` (`t=55031`) → `FAILSAFE`, `rly:OPEN`, `CRITICAL(100%)`**. Offline `ACK` (`t=70031`) recovered `VERIFYING → DEGRADED → PRECHG → CLOSED` (`t=71031–72031`). |
| **Reconnect & `24 → 0` drain** | `77031–109051` | `wifi:1, blynk:1` and `FAULT_CLR COMM_LOST` (`t=77031`); `NORMAL` returned **`5.0 s`** later (`t=82041`). `q` drained **`24 → 0` in `31.0 s`** (`~1.29 s/slot`, `~0.77 msg/s`). |
| **Post-drain steady state** | `109051–113051` | `NORMAL`, `rly:CLOSED`, `ml:"NOMINAL(91–94%)"`, `q:0`, `rssi:-45`, `wifi:1`, `blynk:1`. `risk:47–49` reflects the 60 s rolling window (`t=113 s` is `45 s` past the last `ADC_JUMP`). |

---

## 2. Key Timestamped JSON Excerpts

### Run A — Applied Fixes & Safety (`t = 17–305 s`)
```json
{"ev":"BOOT","mcu":"ESP32-S3","cells":4,"arena_B":1024}
{"t":17001,"state":"SHUTDOWN","rly":"OPEN","ml":"CRITICAL(100%)","risk":26,"ev":"FAULT_SET","fault":"ISO_LOW"}
{"t":20001,"state":"SHUTDOWN","rly":"OPEN","ml":"CRITICAL(100%)","risk":28,"ev":"FAULT_SET","fault":"RELAY_WELD"}
{"t":23001,"ev":"RESET","out":"CLEARED","fault":"RELAY_WELD","ev_rem":4}
{"t":33001,"state":"FAILSAFE","rly":"OPEN","ml":"CRITICAL(100%)","I":100.0,"ev":"FAULT_SET","fault":"OC_CRIT"}
{"t":43001,"state":"FAILSAFE","rly":"OPEN","ml":"CRITICAL(100%)","I":-100.0,"ev":"FAULT_SET","fault":"OC_CRIT"}
{"t":158043,"state":"FAILSAFE","rly":"OPEN","ml":"CRITICAL(97%)","tMax":80.0,"ccl":0,"dcl":0,"ev":"FAULT_SET","fault":"OT_CRIT"}
{"t":162043,"state":"SHUTDOWN","rly":"OPEN","ml":"CRITICAL(100%)","ev":"ACK","out":"ESCALATED","fault":"DTDT_HIGH"}
{"t":190043,"state":"FAILSAFE","rly":"OPEN","ml":"CRITICAL(100%)","ev":"FAULT_SET","fault":"ADC_FROZEN"}
{"t":227063,"state":"FAILSAFE","rly":"OPEN","ml":"CRITICAL(100%)","soc":46.4,"ccl":0,"dcl":0,"ev":"FAULT_SET","fault":"ADC_RANGE"}
{"t":230063,"state":"FAILSAFE","rly":"OPEN","ml":"CRITICAL(100%)","soc":46.4,"ccl":0,"dcl":0,"ev":"FAULT_SET","fault":"OPEN_WIRE"}
{"t":244103,"state":"FAILSAFE","rly":"OPEN","ml":"CRITICAL(100%)","ev":"FAULT_SET","fault":"RELAY_STUCK"}
{"t":279103,"state":"FAILSAFE","rly":"OPEN","ml":"CRITICAL(100%)","rawT":[5,1926],"tMax":27.7,"ccl":0,"dcl":0,"ev":"FAULT_SET","fault":"TEMP_SENS"}
{"ev":"STATUS","state":"NORMAL","relay":"CLOSED","ml":"NOMINAL","conf":96,"q":0,"faults":40,"noise_rej":424,"dropped":0,"ack_retries":0,"max_gap_ms":11}
```

### Run B — Outage Saturation (`q:24`), Offline `OV_CRIT` & Drain (`q: 24 → 0`)
```json
{"t":13010,"state":"NORMAL","rly":"CLOSED","ml":"NOMINAL(96%)","soc":70.4,"I":30.4,"q":0,"rssi":-100,"wifi":0,"blynk":0,"drop":"NONE"}
{"t":24011,"state":"DEGRADED","rly":"CLOSED","ml":"SENSOR(100%)","risk":59,"q":5,"wifi":0,"blynk":0,"ev":"FAULT_SET","fault":"COMM_LOST"}
{"t":43021,"state":"DEGRADED","rly":"CLOSED","ml":"SENSOR(100%)","imb_mV":517,"ccl":0,"dcl":100,"q":24,"wifi":0,"blynk":0,"ev":"FAULT_CLR","fault":"ADC_JUMP"}
{"t":54031,"state":"FAILSAFE","rly":"OPEN","ml":"CRITICAL(100%)","q":24,"wifi":0,"blynk":0,"ev":"FAULT_SET","fault":"OV_WARN"}
{"t":55031,"state":"FAILSAFE","rly":"OPEN","ml":"CRITICAL(100%)","q":24,"wifi":0,"blynk":0,"ev":"FAULT_SET","fault":"OV_CRIT"}
{"t":70031,"state":"FAILSAFE","rly":"OPEN","ml":"CRITICAL(100%)","q":24,"wifi":0,"blynk":0,"ev":"ACK","out":"VERIFYING","fault":"OV_CRIT"}
{"t":72031,"state":"DEGRADED","rly":"CLOSED","ml":"NOMINAL(94%)","q":24,"wifi":0,"blynk":0,"ev":"RELAY","out":"NONE","fault":"NONE"}
{"t":77031,"state":"DEGRADED","rly":"CLOSED","ml":"NOMINAL(92%)","q":24,"wifi":1,"blynk":1,"ev":"FAULT_CLR","fault":"COMM_LOST"}
{"t":82041,"state":"NORMAL","rly":"CLOSED","ml":"NOMINAL(97%)","q":21,"wifi":1,"blynk":1,"ev":"STATE","out":"NONE","fault":"NONE"}
{"t":109051,"state":"NORMAL","rly":"CLOSED","ml":"NOMINAL(94%)","soc":70.2,"I":30.4,"risk":49,"q":0,"rssi":-45,"wifi":1,"blynk":1,"drop":"NONE"}
```

---

## 3. Visual Evidence Summary (`BMS SCREENSHOTS.docx`)

- **Web Analytics Dashboard (4 shots):** Connected to `blr1.blynk.cloud` (`device online` on first 3 shots; `device offline` on 4th after disconnect). All `V0–V20` pins populated, `V8` state badges (`NORMAL`/`FAILSAFE`/`SHUTDOWN` + `DEGRADED` in history), `V9` dynamic button (`ACK / RESET` → `RESET` → `ACK`), `V14` `BURST` / `LIVE`, `V15` summary, `V17` fault chips, `V18/V19` TinyML, `V20` derating/ISO, 60-sample SVG chart, and transition history table. Auth token masked in all captures.
- **SSD1306 OLED HMI (24 shots):** All 4 pages (`STATUS`, `CELLS (*=balance)`, `THERMAL & LIMITS`, `TELEMETRY & ML`), Wi-Fi vs. crossed-out icons, `OFFLINE (Q: 3/24) → REPLAY (Q: 3/24) → BURST (Q: 0/24) → LIVE (Q: 0/24)` progression (`Uptime: 7s → 13s`), and blinking `! CRITICAL FAULT` override across `ISO_LOW`, `RELAY_WELD`, `OC_CRIT`, `ADC_RANGE (CH1–CH4)`, `DTDT_HIGH`, `ADC_FROZEN`, `OV_CRIT`, `RELAY_STUCK`, and `TEMP_SENS`.
- **Wokwi Circuit (8 shots):** `OK` + `MAIN` (`NORMAL`), `CAN loss` switch flipped (`WARN` + `MAIN`, `DEGRADED`), `FAULT` red LED + buzzer (`ISO_LOW`), `FAULT` + **`FAN` blue LED ON** (`DTDT_HIGH`), `PRECHG` + `MAIN` transitions, and idle wiring overview.

---

## 4. Verification Status Summary

| Category | Status | Notes |
| :--- | :--- | :--- |
| **Boot, Precharge & Timing** | **PASS** | `OPEN → CLOSED` clean; `max_gap_ms: 11 ms` steady (`21 ms` peak), 0 WDT resets |
| **Applied Fixes (`h`/`p`, `t`, `o`, `f`)** | **PASS** | Zero cascade faults on `TEMP_SENS` / `OPEN_WIRE`; same-tick `CRITICAL(100%)` on `ADC_FROZEN` |
| **Cell, Current & Isolation** | **PASS** *(minor pending)* | `OV_WARN`/`OV_CRIT`, `UV_WARN`/`UV_CRIT`, `OC_CRIT (±100 A)`, `ISO_LOW` passed; `#7 UT_CHG` & `#9` `'s'` pending |
| **Thermal, Cold Derate & Fan** | **PASS** | `DTDT_HIGH`, `OT_WARN`, `OT_CRIT`, cold `ccl:0, dcl:100`, blue `FAN` LED visually verified |
| **Relays, `SW_CAN` & FSM Flows** | **PASS** *(minor pending)* | `RELAY_STUCK`, `RELAY_WELD`, `SW_CAN`, 3× `ACK` escalation, `RESET` `BLOCKED`/`CLEARED` verified; physical `SW_WELD` & `#27` guards pending |
| **Outage, Saturation & Replay Drain** | **PASS** *(1 stat pending)* | `COMM_LOST` at `~11 s`, `q:24` saturation (`35 s`, 27+ events), offline `OV_CRIT` recovery, full `24 → 0` drain (`31 s`); OLED proves `OFFLINE → REPLAY → BURST → LIVE`. Send `p` during overflow to record numeric `dropped > 0`. |
| **OLED HMI & Live Dashboard** | **PASS** | Verified in `BMS SCREENSHOTS.docx` (36 captures; `*` balance icon not captured) |
| **Open Edge Cases** | **Logged** | See `BUG_LOG.md` (`BUG-06` to `BUG-10`) |
