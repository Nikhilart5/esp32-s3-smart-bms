// ============================================================================
//  ESP32-S3 Smart BMS (Wokwi + Blynk)
//  Core 1: 100 Hz Deterministic Safety, BMS Engine, Display & Serial CLI
//  Core 0: Wi-Fi, Blynk (ONLY core that touches Blynk), Offline Queue Replay
//   Serial Commands (115200): f=freeze j=jump s=spike o=open-wire k=stuck-open
//   d=weld n=net-outage z=fault-storm x=clear c=ACK r=RESET p=status h=help
//   Buttons: RST short press = ACK, hold 1 s = RESET
// ============================================================================
#define BLYNK_TEMPLATE_ID   "TMPLxxxxxxx"   // Paste your Template ID
#define BLYNK_TEMPLATE_NAME "BMS"
#define BLYNK_AUTH_TOKEN    "YourToken"     // Paste your (regenerated) Auth Token

// ===================== COMPILE-TIME SCALING CONSTANTS ==============
#define NUM_CELLS         4      // Change to 8, 12, or 16 to scale pack
#define ENABLE_BLYNK      1      // Set 0 for pure offline Wokwi serial testing
#define SIM_ADC_DITHER    1      // Wokwi ADC is noise-free; add +/-3 mV dither so
                                 // the frozen-ADC detector only fires on a real freeze
#define RELAY_HW_FB       1      // 1 = read aux contact on RELAY_FB (relay module must be
                                 //     wired: COM->3V3, NO->GPIO41). 0 = simulate from coil.
#define RELAY_ACTIVE_HIGH 1

#include <WiFi.h>
#if ENABLE_BLYNK
#include <BlynkSimpleEsp32.h>
#endif
#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

struct BmsInfo;
class FaultFsm;
struct TelemEvent;

// ===================== ESP32-S3 PINOUT ===============
static const uint8_t CELL_PINS[] = {1, 2, 4, 5};
static const uint8_t N_HW_CELLS  = sizeof(CELL_PINS) / sizeof(CELL_PINS[0]);
static const uint8_t I_PIN = 6, T1_PIN = 7, T2_PIN = 8, ISO_PIN = 9;
static const uint8_t LED_G = 10, LED_Y = 11, LED_R = 12, BUZ = 13, FAN = 14;
static const uint8_t K_PRE = 15, K_MAIN = 16;
static const uint8_t SDA_PIN = 17, SCL_PIN = 18;
static const uint8_t BTN_NEXT = 21, BTN_RST = 47, SW_WELD = 39, SW_CAN = 40;
static const uint8_t RELAY_IN = 38, RELAY_FB = 41;
static const uint8_t RELAY_ON_LVL  = RELAY_ACTIVE_HIGH ? HIGH : LOW;
static const uint8_t RELAY_OFF_LVL = RELAY_ACTIVE_HIGH ? LOW  : HIGH;

// ===================== CONSTANTS & THRESHOLDS ===============================
static const float CAP_AH         = 50.0f;
static const float R0_NEW         = 0.002f;
static const uint32_t SAMPLE_MS   = 10;      // 100 Hz control loop
static const uint32_t DISPLAY_MS  = 250;     // 4 Hz display refresh
static const uint32_t PAGE_MS     = 3000;    // Auto-rotate every 3 s
static const uint32_t FROZEN_MS   = 2500;    // Frozen ADC timeout
static const uint32_t JUMP_HOLD_MS = 1000;   // JUMP flag hold time after confirmed jump
static const uint32_t COMM_TO_MS  = 4000;    // Communication loss timeout
static const uint8_t  QUEUE_CAP   = 24;      // Fixed-size offline FIFO

// ===================== FAULT DEFINITIONS ====================================
enum FaultSource : uint8_t { SRC_NONE, SRC_CELL, SRC_THERM, SRC_RELAY, SRC_ADC, SRC_COMM };
enum FaultId : uint8_t {
  F_NONE, F_OV_WARN, F_UV_WARN, F_OV_CRIT, F_UV_CRIT, F_OC_CRIT,
  F_OT_CRIT, F_DTDT, F_OPEN_WIRE, F_TSENS, F_ISO,
  F_ADC_FROZEN, F_ADC_JUMP, F_ADC_RANGE,
  F_RELAY_WELD, F_RELAY_STUCK, F_PRECHARGE, F_COMM_LOST,
  F_COUNT
};
enum SystemState : uint8_t { ST_NORMAL, ST_DEGRADED, ST_FAILSAFE, ST_SHUTDOWN };
enum RelayState  : uint8_t { RLY_OPEN, RLY_PRECHARGE, RLY_CLOSED, RLY_FAULT };
enum Trend       : uint8_t { TREND_FLAT, TREND_RISING, TREND_FALLING };

struct FaultMeta { const char* name; FaultSource src; uint8_t severity; }; // 1=Degraded, 2=Failsafe, 3=Shutdown
static const FaultMeta FAULT_META[F_COUNT] = {
  {"NONE", SRC_NONE, 0},
  {"OV_WARN",     SRC_CELL,  1}, {"UV_WARN",    SRC_CELL,  1},
  {"OV_CRIT",     SRC_CELL,  2}, {"UV_CRIT",    SRC_CELL,  2},
  {"OC_CRIT",     SRC_CELL,  2}, {"OT_CRIT",    SRC_THERM, 2},
  {"DTDT_HIGH",   SRC_THERM, 2}, {"OPEN_WIRE",  SRC_CELL,  2},
  {"TEMP_SENS",   SRC_ADC,   2}, {"ISO_LOW",    SRC_CELL,  2},
  {"ADC_FROZEN",  SRC_ADC,   2}, {"ADC_JUMP",   SRC_ADC,   1},
  {"ADC_RANGE",   SRC_ADC,   2}, {"RELAY_WELD", SRC_RELAY, 3},
  {"RELAY_STUCK", SRC_RELAY, 2}, {"PRECHG_TO",  SRC_RELAY, 2},
  {"COMM_LOST",   SRC_COMM,  1}
};

static const char* stateName(uint8_t s) {
  static const char* n[] = {"NORMAL", "DEGRADED", "FAILSAFE", "SHUTDOWN"};
  return s < 4 ? n[s] : "?";
}
static const char* relayName(uint8_t r) {
  static const char* n[] = {"OPEN", "PRECHG", "CLOSED", "FAULT"};
  return r < 4 ? n[r] : "?";
}
static const char* srcName(FaultSource s) {
  static const char* n[] = {"NONE", "CELL", "THERM", "RELAY", "ADC", "COMM"};
  return s < 6 ? n[s] : "?";
}
static inline uint32_t fbit(FaultId id) { return 1UL << id; }

// ===================== MODULAR BMS ENGINE ===========================
struct BmsInfo {
  float v[NUM_CELLS], vMin, vMax, vPack, imbalanceV, imbSlopeMvS, thrWarnV;
  float currentA, t1, t2, tMax, dtdt, isoOhmV;
  float soc, soh, dcl, ccl;
  uint8_t weakIdx, strongIdx, balMask;
  Trend trend;
};

class BmsEngine {
public:
  void begin(float initV, uint32_t now) {
    soc_ = socFromV(initV);
    soh_ = 100.0f;
    P_ = 0.05f;
    prevImb_ = 0;
    for (int i = 0; i < 5; i++) tHist_[i] = 25.0f;
    tIdx_ = 0; last1s_ = now; vPrev_ = initV; iPrev_ = 0;
    info_.soc = soc_ * 100.0f;
    info_.soh = soh_;
  }

  const BmsInfo& update(const float* v, float I, float t1, float t2, float iso, uint32_t now) {
    info_.currentA = I; info_.t1 = t1; info_.t2 = t2;
    info_.tMax = max(t1, t2); info_.isoOhmV = iso;
    if (!tInit_) { for (int k = 0; k < 5; k++) tHist_[k] = info_.tMax; tInit_ = true; }
    float vmin = 99.0f, vmax = -1.0f, sum = 0.0f;
    uint8_t wi = 0, si = 0;
    for (uint8_t i = 0; i < NUM_CELLS; i++) {
      info_.v[i] = v[i];
      sum += v[i];
      if (v[i] < vmin) { vmin = v[i]; wi = i; }
      if (v[i] > vmax) { vmax = v[i]; si = i; }
    }
    info_.vPack = sum; info_.vMin = vmin; info_.vMax = vmax;
    info_.weakIdx = wi; info_.strongIdx = si;
    info_.imbalanceV = vmax - vmin;

    // Adaptive imbalance threshold based on SoC & discharge C-rate
    float cRate = fabsf(I) / CAP_AH;
    float baseThr = (info_.soc < 20.0f || info_.soc > 90.0f) ? 0.050f : 0.030f;
    info_.thrWarnV = baseThr + min(0.040f, cRate * 0.025f);

    // 1-state EKF SoC (coulomb count + OCV correction)
    float avgV = sum / NUM_CELLS;
    float s = soc_ - I * (SAMPLE_MS * 0.001f) / (CAP_AH * 3600.0f);
    P_ += 1e-7f;
    float H = (ocv(s + 0.01f) - ocv(s - 0.01f)) / 0.02f;
    float K = P_ * H / (H * P_ * H + 0.5f);
    s += K * (avgV - (ocv(s) - I * R0_NEW));
    P_ *= (1.0f - K * H);
    soc_ = constrain(s, 0.0f, 1.0f);
    info_.soc = soc_ * 100.0f;

    // 1 Hz thermal dT/dt, imbalance slope & SoH resistance update
    if (now - last1s_ >= 1000) {
      float dt = (now - last1s_) * 0.001f;
      last1s_ = now;
      info_.dtdt = (info_.tMax - tHist_[tIdx_]) / 5.0f;
      tHist_[tIdx_] = info_.tMax;
      tIdx_ = (tIdx_ + 1) % 5;

      float slope = ((info_.imbalanceV - prevImb_) * 1000.0f) / max(0.5f, dt);
      info_.imbSlopeMvS = 0.6f * info_.imbSlopeMvS + 0.4f * slope;
      prevImb_ = info_.imbalanceV;
      info_.trend = info_.imbSlopeMvS > 2.0f ? TREND_RISING :
                    info_.imbSlopeMvS < -2.0f ? TREND_FALLING : TREND_FLAT;

      float dI = I - iPrev_, dV = avgV - vPrev_;
      if (fabsf(dI) > 15.0f) {
        float r = -dV / dI;
        if (r > 0.001f && r < 0.015f)
          soh_ = 0.9f * soh_ + 0.1f * constrain(100.0f - (r / R0_NEW - 1.0f) * 20.0f, 0.0f, 100.0f);
      }
      iPrev_ = I; vPrev_ = avgV;
    }
    info_.soh = soh_;

    // Real-time SoP: DCL / CCL derating
    float d = 100.0f * min(derate(info_.tMax, 45, 60), derate(-vmin, -3.2f, -2.8f));
    float c = 50.0f  * min(derate(info_.tMax, 40, 45), derate(vmax, 4.1f, 4.2f));
    if (min(t1, t2) < 0.0f) c = 0.0f;
    info_.dcl = d; info_.ccl = c;

    // Passive balancing mask (decision logic)
    uint8_t bm = 0;
    if (fabsf(I) <= 1.0f && info_.tMax < 55.0f && info_.imbalanceV > info_.thrWarnV) {
      for (uint8_t i = 0; i < min((int)NUM_CELLS, 8); i++)
        if (v[i] > 3.6f && v[i] > vmin + 0.015f) bm |= (1 << i);
    }
    info_.balMask = bm;
    return info_;
  }

  const BmsInfo& info() const { return info_; }

private:
  BmsInfo info_{};
  float soc_ = 0.5f, soh_ = 100.0f, P_ = 0.05f, prevImb_ = 0, vPrev_ = 0, iPrev_ = 0;
  float tHist_[5]{};
  uint8_t tIdx_ = 0;
  uint32_t last1s_ = 0;
  bool tInit_ = false;

  static float derate(float x, float full, float zero) {
    return constrain((zero - x) / (zero - full), 0.0f, 1.0f);
  }
  static float ocv(float s) {
    static const float T[11] = {3.00f,3.45f,3.55f,3.62f,3.68f,3.74f,3.82f,3.90f,3.98f,4.08f,4.20f};
    s = constrain(s, 0.0f, 0.999f);
    int i = (int)(s * 10);
    return T[i] + (T[i+1] - T[i]) * (s * 10 - i);
  }
  static float socFromV(float v) {
    float lo = 0, hi = 1;
    for (int k = 0; k < 16; k++) { float m = 0.5f * (lo + hi); if (ocv(m) < v) lo = m; else hi = m; }
    return lo;
  }
};

// ===================== SENSOR GUARD (Anomalies vs Noise) ============
enum SensorFlag : uint8_t { SF_NONE = 0, SF_FROZEN = 1, SF_JUMP = 2, SF_RANGE = 4 };

class SensorGuard {
public:
  void begin(uint8_t n, float lo, float hi, float jumpThr, float eps, uint32_t frozenMs) {
    n_ = n; lo_ = lo; hi_ = hi; jumpThr_ = jumpThr; eps_ = eps; frozenMs_ = frozenMs;
    memset(flags_, 0, sizeof(flags_));
    memset(sameMs_, 0, sizeof(sameMs_));
    memset(spikeCnt_, 0, sizeof(spikeCnt_));
    memset(jumpHold_, 0, sizeof(jumpHold_));
    init_ = false; noiseRej_ = 0;
  }
  void update(const float* raw, float* clean, uint32_t now) {
    (void)now;
    for (uint8_t i = 0; i < n_; i++) {
      flags_[i] = SF_NONE;
      if (!init_) { last_[i] = raw[i]; clean[i] = raw[i]; continue; }

      // JUMP flag is held for a while so a confirmed jump is not a one-tick blip
      if (jumpHold_[i]) {
        flags_[i] |= SF_JUMP;
        jumpHold_[i] = (jumpHold_[i] > SAMPLE_MS) ? jumpHold_[i] - SAMPLE_MS : 0;
      }
      if (raw[i] < lo_ || raw[i] > hi_) flags_[i] |= SF_RANGE;

      float delta = fabsf(raw[i] - last_[i]);
      if (delta > jumpThr_) {
        // Short spike (<=3 samples) = noise: reject and keep last good value
        if (spikeCnt_[i] < 3) { spikeCnt_[i]++; noiseRej_++; clean[i] = last_[i]; continue; }
        // Sustained jump: flag it, but ACCEPT the new value so OV/UV/OC checks
        // still see the real signal (holding a stale value would hide real faults)
        flags_[i] |= SF_JUMP; jumpHold_[i] = JUMP_HOLD_MS;
      } else {
        spikeCnt_[i] = 0;
      }

      if (delta < eps_) {
        sameMs_[i] += SAMPLE_MS;
        if (sameMs_[i] >= frozenMs_) flags_[i] |= SF_FROZEN;
      } else {
        sameMs_[i] = 0;
      }
      last_[i] = raw[i];
      clean[i] = raw[i];
    }
    init_ = true;
  }
  uint8_t flags(uint8_t i) const { return i < n_ ? flags_[i] : 0; }
  uint32_t noiseRejected() const { return noiseRej_; }

private:
  uint8_t n_ = 0, flags_[NUM_CELLS]{}, spikeCnt_[NUM_CELLS]{};
  float lo_ = 0, hi_ = 5, jumpThr_ = 0.35f, eps_ = 0.002f, last_[NUM_CELLS]{};
  uint32_t frozenMs_ = 2500, sameMs_[NUM_CELLS]{}, jumpHold_[NUM_CELLS]{}, noiseRej_ = 0;
  bool init_ = false;
};

// ===================== NON-BLOCKING RELAY CONTROLLER ================
class RelayController {
public:
  void begin(uint32_t now) { st_ = RLY_OPEN; stMs_ = now; want_ = true; weld_ = false; stuck_ = false; }
  void setWant(bool w) { want_ = w; }
  RelayState state() const { return st_; }
  bool precharging() const { return st_ == RLY_PRECHARGE; }
  bool coilMain() const { return st_ == RLY_CLOSED; }
  bool weldFault() const { return weld_; }
  bool stuckFault() const { return stuck_; }

  void update(bool fbClosed, float vPack, uint32_t now) {
    weld_  = (st_ == RLY_OPEN   && (now - stMs_ > 400) && fbClosed);   // must be < 1000 ms OPEN dwell
    stuck_ = (st_ == RLY_CLOSED && (now - stMs_ > 150) && !fbClosed);  // contact settle time

    RelayState next = st_;
    if (!want_) {
      next = RLY_OPEN;
    } else if (st_ == RLY_OPEN && (now - stMs_ >= 1000)) {
      next = RLY_PRECHARGE; busV_ = 0.0f;
    } else if (st_ == RLY_PRECHARGE) {
      busV_ += (vPack - busV_) * (SAMPLE_MS * 0.001f) / 0.3f;
      if (busV_ >= 0.95f * max(vPack, 1.0f)) next = RLY_CLOSED;
      else if (now - stMs_ >= 2500) next = RLY_FAULT;
    }
    if (next != st_) { st_ = next; stMs_ = now; }
  }
private:
  RelayState st_ = RLY_OPEN;
  uint32_t stMs_ = 0;
  bool want_ = true, weld_ = false, stuck_ = false;
  float busV_ = 0.0f;
};

// ===================== DETERMINISTIC FAULT FSM ======================
struct TransitionLog { uint32_t ms; SystemState from, to; uint8_t faultId; uint8_t ch; };

class FaultFsm {
public:
  void begin() {
    st_ = ST_NORMAL; active_ = 0; latched_ = 0; prevCond_ = 0;
    faultCount_ = 0; transitions_ = 0; ackReq_ = false; resetReq_ = false;
    recoveryOkMs_ = 0; verifying_ = false; clrSet_ = false;
    logHead_ = logTail_ = 0;
  }
  // Called from Core 1 (buttons/serial) and Core 0 (Blynk) -> flags are volatile
  void requestAck()   { ackReq_ = true; }
  void requestReset() { resetReq_ = true; }
  SystemState state() const { return st_; }
  uint32_t activeMask() const { return active_; }
  uint32_t latchedMask() const { return latched_; }
  uint32_t faultCount() const { return faultCount_; }
  uint32_t transitions() const { return transitions_; }
  bool wantRelayClosed() const { return st_ == ST_NORMAL || st_ == ST_DEGRADED; }
  bool faultScreenActive() const { return st_ == ST_FAILSAFE || st_ == ST_SHUTDOWN; }

  // Most severe fault wins; ties go to the higher id
  uint8_t topFault() const {
    uint32_t m = active_ | latched_;
    int best = -1; uint8_t bestSev = 0;
    for (uint8_t i = 0; i < F_COUNT; i++)
      if ((m & (1UL << i)) && FAULT_META[i].severity >= bestSev) { bestSev = FAULT_META[i].severity; best = i; }
    return best < 0 ? (uint8_t)F_NONE : (uint8_t)best;
  }
  uint8_t topChannel() const { return ch_[topFault()]; }

  void update(uint32_t now, uint32_t condMask, const uint8_t* ch) {
    bool ack = ackReq_, rst = resetReq_;      // snapshot, then clear
    ackReq_ = false; resetReq_ = false;

    active_ = condMask;
    uint32_t newlySet = condMask & ~prevCond_;
    prevCond_ = condMask;

    uint8_t maxSev = 0;
    for (uint8_t i = 0; i < F_COUNT; i++) {
      if (newlySet & (1UL << i)) faultCount_++;
      if (condMask & (1UL << i)) {
        ch_[i] = ch[i];
        if (FAULT_META[i].severity >= 2) latched_ |= (1UL << i);
        if (FAULT_META[i].severity > maxSev) maxSev = FAULT_META[i].severity;
      }
    }

    SystemState next = st_;
    switch (st_) {
      case ST_NORMAL:
        if (maxSev >= 3) next = ST_SHUTDOWN;
        else if (maxSev == 2) next = ST_FAILSAFE;
        else if (maxSev == 1) next = ST_DEGRADED;
        break;
      case ST_DEGRADED:
        if (maxSev >= 3) next = ST_SHUTDOWN;
        else if (maxSev == 2) next = ST_FAILSAFE;
        else if (maxSev == 1) clrSet_ = false;
        else {                                   // maxSev == 0: require 3 s clear
          if (!clrSet_) { clrSet_ = true; clrMs_ = now; }
          if (now - clrMs_ >= 3000) next = ST_NORMAL;
        }
        break;
      case ST_FAILSAFE:
        if (maxSev >= 3) { next = ST_SHUTDOWN; verifying_ = false; break; }
        if (ack && maxSev < 2) { verifying_ = true; recoveryOkMs_ = now; }
        if (verifying_) {
          if (maxSev >= 2) verifying_ = false;
          else if (now - recoveryOkMs_ >= 1500) { // Verified recovery window
            latched_ = 0; verifying_ = false;
            next = (maxSev == 1) ? ST_DEGRADED : ST_NORMAL;
          }
        }
        break;
      case ST_SHUTDOWN:
        if (rst && maxSev < 2) { latched_ = 0; next = ST_NORMAL; }
        break;
    }

    if (next != st_) {
      clrSet_ = false;
      uint8_t fid = topFault();
      logTransition(now, st_, next, fid, ch_[fid]);
      st_ = next;
      transitions_++;
    }
  }

  void popLogs() {
    while (logTail_ != logHead_) {
      TransitionLog& t = logs_[logTail_];
      Serial.printf("{\"t\":%lu,\"ev\":\"STATE\",\"from\":\"%s\",\"to\":\"%s\",\"fault\":%u,\"name\":\"%s\",\"src\":\"%s\",\"ch\":%u}\n",
        (unsigned long)t.ms, stateName(t.from), stateName(t.to), t.faultId,
        FAULT_META[t.faultId].name, srcName(FAULT_META[t.faultId].src), t.ch);
      logTail_ = (logTail_ + 1) % 8;
    }
  }

private:
  SystemState st_ = ST_NORMAL;
  uint32_t active_ = 0, latched_ = 0, prevCond_ = 0;
  uint32_t faultCount_ = 0, transitions_ = 0, recoveryOkMs_ = 0;
  volatile bool ackReq_ = false, resetReq_ = false;
  bool verifying_ = false;
  bool clrSet_ = false; uint32_t clrMs_ = 0;
  uint8_t ch_[F_COUNT]{};
  TransitionLog logs_[8]{};
  uint8_t logHead_ = 0, logTail_ = 0;

  void logTransition(uint32_t ms, SystemState f, SystemState t, uint8_t fid, uint8_t ch) {
    logs_[logHead_] = {ms, f, t, fid, ch};
    logHead_ = (logHead_ + 1) % 8;
    if (logHead_ == logTail_) logTail_ = (logTail_ + 1) % 8;   // overwrite oldest
  }
};

// ===================== FLICKER-FREE OLED ENGINE =====================
class DisplayEngine {
public:
  void begin() {
    oled_.begin(SSD1306_SWITCHCAPVCC, 0x3C);
    oled_.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
    oled_.setTextSize(1);
    oled_.clearDisplay();
    oled_.display();
    memset(prev_, 0, sizeof(prev_));
    lastPageMs_ = millis();
    forceRedraw_ = true;
  }
  void nextPage() { page_ = (page_ + 1) % 4; lastPageMs_ = millis(); forceRedraw_ = true; }

  void render(uint32_t now, bool faultOverride, const BmsInfo& b, const FaultFsm& fsm,
              const RelayController& rly, bool netOnline, bool replaying, int rssi, uint8_t qDepth) {
    if (!faultOverride && (now - lastPageMs_ >= PAGE_MS)) {
      lastPageMs_ = now;
      page_ = (page_ + 1) % 4;
    }
    char lines[6][22];
    memset(lines, 0, sizeof(lines));

    if (faultOverride) {
      uint8_t fid = fsm.topFault();
      bool blink = ((now / 400) & 1);
      snprintf(lines[0], 22, "%s CRITICAL FAULT", blink ? "!" : " ");
      snprintf(lines[1], 22, "STATE: %s", stateName(fsm.state()));
      snprintf(lines[2], 22, "CODE : %s", FAULT_META[fid].name);
      snprintf(lines[3], 22, "SRC  : %s CH%u", srcName(FAULT_META[fid].src), (unsigned)fsm.topChannel() + 1);
      snprintf(lines[4], 22, "RLY  : %s", relayName(rly.state()));
      snprintf(lines[5], 22, "%s", fsm.state() == ST_SHUTDOWN ? "HOLD RST 1s TO CLEAR" : "PRESS ACK TO RECOVER");
    } else if (page_ == 0) {
      snprintf(lines[0], 22, "STATUS  %-10s", stateName(fsm.state()));
      snprintf(lines[1], 22, "SoC: %5.1f%% SoH:%3.0f%%", b.soc, b.soh);
      snprintf(lines[2], 22, "Pack:%5.2fV I:%5.1fA", b.vPack, b.currentA);
      snprintf(lines[3], 22, "Tmax:%4.1fC RLY:%-6s", b.tMax, relayName(rly.state()));
      snprintf(lines[4], 22, "W:C%u %.2f S:C%u %.2f", b.weakIdx + 1, b.vMin, b.strongIdx + 1, b.vMax);
      snprintf(lines[5], 22, "Imb:%3.0fmV Thr:%3.0fmV", b.imbalanceV * 1000, b.thrWarnV * 1000);
    } else if (page_ == 1) {
      snprintf(lines[0], 22, "CELLS (*=balance)");
      for (uint8_t i = 0; i < min((int)NUM_CELLS, 4); i++) {
        snprintf(lines[i + 1], 22, "C%u: %.3fV %s", i + 1, b.v[i], ((b.balMask >> i) & 1) ? "*" : " ");
      }
      snprintf(lines[5], 22, "Trend: %s %.1fmV/s",
               b.trend == TREND_RISING ? "UP" : b.trend == TREND_FALLING ? "DN" : "FLAT", b.imbSlopeMvS);
    } else if (page_ == 2) {
      snprintf(lines[0], 22, "THERMAL & LIMITS");
      snprintf(lines[1], 22, "T1:%4.1fC  T2:%4.1fC", b.t1, b.t2);
      snprintf(lines[2], 22, "dT/dt: %.2f C/s", b.dtdt);
      snprintf(lines[3], 22, "ISO  : %.0f ohm/V", b.isoOhmV);
      snprintf(lines[4], 22, "DCL  : %.0f A", b.dcl);
      snprintf(lines[5], 22, "CCL  : %.0f A", b.ccl);
    } else {
      snprintf(lines[0], 22, "TELEMETRY & FSM");
      snprintf(lines[1], 22, "WiFi: %s %ddBm", netOnline ? "ON " : "OFF", rssi);
      snprintf(lines[2], 22, "Mode: %s", !netOnline ? "OFFLINE" : (replaying ? "REPLAY" : "LIVE"));
      snprintf(lines[3], 22, "Queue Depth: %u/%u", qDepth, QUEUE_CAP);
      snprintf(lines[4], 22, "Faults: %lu", (unsigned long)fsm.faultCount());
      snprintf(lines[5], 22, "Uptime: %lus", (unsigned long)(now / 1000));
    }

    // Differential redraw: ONLY update lines whose text changed
    bool dirty = false;
    for (int i = 0; i < 6; i++) {
      if (forceRedraw_ || strcmp(lines[i], prev_[i]) != 0) {
        oled_.setCursor(0, i * 10 + 2);
        oled_.print("                     ");   // 21 blanks, black bg
        oled_.setCursor(0, i * 10 + 2);
        oled_.print(lines[i]);
        strncpy(prev_[i], lines[i], 21);
        prev_[i][21] = 0;
        dirty = true;
      }
    }
    forceRedraw_ = false;
    if (dirty) oled_.display();
  }

private:
  Adafruit_SSD1306 oled_{128, 64, &Wire, -1};
  char prev_[6][22]{};
  uint8_t page_ = 0;
  uint32_t lastPageMs_ = 0;
  bool forceRedraw_ = false;
};

// ===================== OFFLINE QUEUE + TELEMETRY ================
struct TelemEvent {
  uint32_t ms;
  float v[NUM_CELLS], imbMv, soc, soh, cur, tMax;
  uint8_t state, relay, weak, strong, risk, queued, crit;
  int rssi;
};

class OfflineQueue {
public:
  bool push(const TelemEvent& e) {
    if (count_ >= QUEUE_CAP) {            // drop oldest NON-critical event, else oldest
      uint8_t victim = 0;
      for (uint8_t k = 0; k < count_; k++)
        if (!buf_[(tail_ + k) % QUEUE_CAP].crit) { victim = k; break; }
      for (uint8_t k = victim; k + 1 < count_; k++)
        buf_[(tail_ + k) % QUEUE_CAP] = buf_[(tail_ + k + 1) % QUEUE_CAP];
      head_ = (head_ + QUEUE_CAP - 1) % QUEUE_CAP; count_--; dropped_++;
    }
    buf_[head_] = e;
    head_ = (head_ + 1) % QUEUE_CAP; count_++;
    return true;
  }
  bool pop(TelemEvent& out) {
    if (!count_) return false;
    out = buf_[tail_]; tail_ = (tail_ + 1) % QUEUE_CAP; count_--;
    return true;
  }
  uint8_t depth() const { return count_; }
  uint32_t dropped() const { return dropped_; }
private:
  TelemEvent buf_[QUEUE_CAP]{};
  volatile uint8_t head_ = 0, tail_ = 0, count_ = 0;
  uint32_t dropped_ = 0;
};

// Shared globals between Core 1 (BMS) and Core 0 (Telemetry)
static BmsEngine bms;
static SensorGuard cellGuard, curGuard;
static RelayController relay;
static FaultFsm fsm;
static DisplayEngine display;
static OfflineQueue oq;
static portMUX_TYPE qMux = portMUX_INITIALIZER_UNLOCKED;     // guards oq
static portMUX_TYPE tMux = portMUX_INITIALIZER_UNLOCKED;     // guards g_summary

static volatile bool g_simOutage = false, g_netOnline = false, g_replaying = false;
static volatile int g_rssi = -100;
static volatile uint32_t g_lastOnlineMs = 0;
static volatile uint8_t g_risk = 0;
static char g_summary[112] = "NORMAL | System nominal.";   // plain buffer, no String (cross-core safe)

// Fault injection state
struct Inject { bool freeze, jump, spike, openWire, stuckOpen, weld, storm; float frozenV; } inj;
static float lastRawV[NUM_CELLS]{};

static float computeRisk(const BmsInfo& b, const FaultFsm& f) {
  float r = 0.0f;
  r += constrain((b.imbalanceV * 1000.0f) * 0.5f, 0.0f, 35.0f);
  r += constrain(f.faultCount() * 6.0f, 0.0f, 35.0f);
  r += (b.soc < 20.0f) ? (20.0f - b.soc) * 1.0f : 0.0f;
  r += (b.tMax > 40.0f) ? (b.tMax - 40.0f) * 1.0f : 0.0f;
  return constrain(r, 0.0f, 100.0f);
}

static bool debounce(uint8_t id, bool cond, uint32_t ms) {
  static uint32_t cnt[F_COUNT]{};
  cnt[id] = cond ? min((uint32_t)(cnt[id] + SAMPLE_MS), ms) : 0;
  return cnt[id] >= ms;
}

// Hysteresis + separate trip / release debounce times
static bool hyst(uint8_t id, float x, float trip, float rel, bool above, uint32_t aMs, uint32_t rMs) {
  static bool st[F_COUNT]; static uint32_t cnt[F_COUNT];
  bool chg = st[id] ? (above ? x < rel : x > rel) : (above ? x > trip : x < trip);
  uint32_t lim = st[id] ? rMs : aMs;
  if (chg) { cnt[id] = min((uint32_t)(cnt[id] + SAMPLE_MS), lim); if (cnt[id] >= lim) { st[id] = !st[id]; cnt[id] = 0; } }
  else cnt[id] = 0;
  return st[id];
}

static float ntcC(int raw) {
  raw = constrain(raw, 1, 4094);
  return 1.0f / (logf(1.0f / (4095.0f / raw - 1.0f)) / 3950.0f + 1.0f / 298.15f) - 273.15f;
}

static int readAvg(uint8_t pin) {
  long s = 0; for (int k = 0; k < 4; k++) s += analogRead(pin);
  return s / 4;
}

#if ENABLE_BLYNK
// Runs on Core 0 ONLY — Blynk is not thread-safe.
static void pushBlynk(const TelemEvent& e) {
  if (!Blynk.connected()) return;
  for (uint8_t i = 0; i < min((int)NUM_CELLS, 4); i++) Blynk.virtualWrite(V0 + i, e.v[i]);
  Blynk.virtualWrite(V4, e.cur);
  Blynk.virtualWrite(V5, e.tMax);
  Blynk.virtualWrite(V6, e.soc);
  Blynk.virtualWrite(V7, e.soh);
  char st[24];
  snprintf(st, sizeof(st), "%s | %s", stateName(e.state), relayName(e.relay));
  Blynk.virtualWrite(V8, st);
  Blynk.virtualWrite(V10, e.risk);
  Blynk.virtualWrite(V11, e.imbMv);
  Blynk.virtualWrite(V12, e.rssi);
  Blynk.virtualWrite(V13, oq.depth());
  Blynk.virtualWrite(V14, e.queued ? "REPLAY" : "LIVE");
  char sum[sizeof(g_summary)];
  portENTER_CRITICAL(&tMux);
  strlcpy(sum, g_summary, sizeof(sum));
  portEXIT_CRITICAL(&tMux);
  Blynk.virtualWrite(V15, sum);
}

BLYNK_WRITE(V9) { if (param.asInt()) fsm.requestReset(); }
#else
static void pushBlynk(const TelemEvent&) {}
#endif

// Core 0: Wi-Fi + Blynk + Offline Queue drain (single consumer of the queue)
void telemetryTask(void*) {
  uint32_t lastWifiTry = 0, lastSend = 0;
  WiFi.mode(WIFI_STA);
  WiFi.begin("Wokwi-GUEST", "", 6);
#if ENABLE_BLYNK
  Blynk.config(BLYNK_AUTH_TOKEN);
#endif
  for (;;) {
    uint32_t now = millis();
    if (g_simOutage) {
      g_netOnline = false; g_rssi = -100;
    } else if (WiFi.status() != WL_CONNECTED) {
      g_netOnline = false; g_rssi = -100;
      if (now - lastWifiTry >= 5000) { lastWifiTry = now; WiFi.reconnect(); }
    } else {
      g_rssi = WiFi.RSSI();
#if ENABLE_BLYNK
      if (Blynk.connected()) { Blynk.run(); g_netOnline = true; }
      else { g_netOnline = false; if (now - lastWifiTry >= 3000) { lastWifiTry = now; Blynk.connect(4000); } }
#else
      g_netOnline = true;
#endif
    }
    if (g_netOnline) g_lastOnlineMs = now;

    // Drain queue in FIFO order; events older than 1.5 s are flagged as REPLAY
    if (g_netOnline && (now - lastSend >= 1000)) {
      TelemEvent ev; bool has;
      portENTER_CRITICAL(&qMux);
      has = oq.pop(ev);
      portEXIT_CRITICAL(&qMux);
      if (has) {
        lastSend = now;
        ev.queued = (now - ev.ms) > 1500;
        g_replaying = ev.queued;
        pushBlynk(ev);
      } else {
        g_replaying = false;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

static void handleCmd(char c) {
  switch (c) {
    case 'f': inj.freeze = !inj.freeze; if (inj.freeze) inj.frozenV = lastRawV[NUM_CELLS > 1 ? 1 : 0]; break;
    case 'j': inj.jump = !inj.jump; break;
    case 's': inj.spike = true; break;
    case 'o': inj.openWire = !inj.openWire; break;
    case 'k': inj.stuckOpen = !inj.stuckOpen; break;
    case 'd': inj.weld = !inj.weld; break;
    case 'n': g_simOutage = !g_simOutage; break;
    case 'z': inj.storm = !inj.storm; break;
    case 'x': memset(&inj, 0, sizeof(inj)); g_simOutage = false; break;
    case 'c': fsm.requestAck(); break;
    case 'r': fsm.requestReset(); break;
    case 'p':
      Serial.printf("{\"ev\":\"STATUS\",\"state\":\"%s\",\"relay\":\"%s\",\"risk\":%u,\"q\":%u,\"faults\":%lu,\"noise_rej\":%lu,\"dropped\":%lu}\n",
        stateName(fsm.state()), relayName(relay.state()), (unsigned)g_risk, oq.depth(),
        (unsigned long)fsm.faultCount(), (unsigned long)cellGuard.noiseRejected(),
        (unsigned long)oq.dropped());
      break;
    case 'h':
      Serial.println("cmds: f=freeze j=jump s=spike o=open k=stuck d=weld n=netOutage z=storm x=clear c=ACK r=RESET p=status");
      break;
  }
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  for (uint8_t p : {LED_G, LED_Y, LED_R, BUZ, FAN, K_PRE, K_MAIN}) pinMode(p, OUTPUT);
  for (uint8_t p : {BTN_NEXT, BTN_RST, SW_WELD, SW_CAN}) pinMode(p, INPUT_PULLUP);
  pinMode(RELAY_IN, OUTPUT);
  digitalWrite(RELAY_IN, RELAY_OFF_LVL);   // mode first, then level (digitalWrite on a non-output pin is unreliable)
  pinMode(RELAY_FB, INPUT_PULLDOWN);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);              // shorter OLED transfers -> less control-loop jitter
  display.begin();

  float initV = readAvg(CELL_PINS[0]) * 4.5f / 4095.0f;
  bms.begin(initV, millis());
  cellGuard.begin(NUM_CELLS, 0.2f, 4.48f, 0.35f, 0.002f, FROZEN_MS);
  curGuard.begin(1, -110.0f, 110.0f, 50.0f, 0.01f, FROZEN_MS);
  relay.begin(millis());
  fsm.begin();

  // 8 KB stack: Wi-Fi + Blynk + snprintf overflow 4 KB
  xTaskCreatePinnedToCore(telemetryTask, "telem", 8192, NULL, 1, NULL, 0);
  Serial.println("{\"ev\":\"BOOT\",\"mcu\":\"ESP32-S3\",\"cells\":" + String(NUM_CELLS) + "}");
}

void loop() {
  static uint32_t tCtl = 0, tUi = 0, tTelem = 0, tLog = 0, tHb = 0, tText = 0;
  static float prevImb = 0, prevCur = 0, prevT = 0, prevSoc = 0;
  static uint8_t prevState = 255;
  static bool btnNextLast = HIGH, btnRstLast = HIGH, rstHeld = false;
  static uint32_t rstDownMs = 0;

  while (Serial.available()) handleCmd((char)Serial.read());

  uint32_t now = millis();
  // Buttons: Next page (GPIO21), ACK short / RESET 1 s hold (GPIO47)
  bool bn = digitalRead(BTN_NEXT);
  if (btnNextLast == HIGH && bn == LOW) display.nextPage();
  btnNextLast = bn;

  bool br = digitalRead(BTN_RST);
  if (btnRstLast == HIGH && br == LOW) { rstDownMs = now; rstHeld = false; }
  if (br == LOW && !rstHeld && (now - rstDownMs >= 1000)) { rstHeld = true; fsm.requestReset(); }
  if (btnRstLast == LOW && br == HIGH && !rstHeld) fsm.requestAck();
  btnRstLast = br;

  // -------- 100 Hz Deterministic Control Loop --------
  if (now - tCtl >= SAMPLE_MS) {
    tCtl = now;
    float rawV[NUM_CELLS], cleanV[NUM_CELLS], rawI, cleanI;
    for (uint8_t i = 0; i < NUM_CELLS; i++) {
      rawV[i] = (i < N_HW_CELLS) ? (readAvg(CELL_PINS[i]) * 4.5f / 4095.0f) : rawV[0];
#if SIM_ADC_DITHER
      rawV[i] += random(-3, 4) * 0.001f;
#endif
      lastRawV[i] = rawV[i];
    }
    if (inj.freeze && NUM_CELLS > 1) rawV[1] = inj.frozenV;
    if (inj.jump && NUM_CELLS > 2)   rawV[2] += 0.45f;
    if (inj.openWire)                rawV[NUM_CELLS - 1] = 0.0f;
    if (inj.spike)                 { rawV[0] += 0.50f; inj.spike = false; }
    if (inj.storm)                 { rawV[random(NUM_CELLS)] += (random(2) ? 0.5f : -0.5f); }

    rawI = readAvg(I_PIN) * 200.0f / 4095.0f - 100.0f;
    if (fabsf(rawI) < 0.5f) rawI = 0.0f;
    int r1 = analogRead(T1_PIN), r2 = analogRead(T2_PIN);
    float t1 = ntcC(r1), t2 = ntcC(r2);
    float iso = readAvg(ISO_PIN) * 1000.0f / 4095.0f;

    cellGuard.update(rawV, cleanV, now);
    curGuard.update(&rawI, &cleanI, now);
    const BmsInfo& b = bms.update(cleanV, cleanI, t1, t2, iso, now);

    // Fault evaluation with debounce / hysteresis
    uint32_t cond = 0; uint8_t ch[F_COUNT]{};
    bool openW = (b.vMin < 0.5f || b.vMax > 4.45f);
    if (hyst(F_OV_WARN, b.vMax, 4.15f, 4.10f, true, 100, 1000)) { cond |= fbit(F_OV_WARN); ch[F_OV_WARN] = b.strongIdx; }
    if (hyst(F_UV_WARN, openW ? 3.3f : b.vMin, 3.0f, 3.1f, false, 100, 1000)) { cond |= fbit(F_UV_WARN); ch[F_UV_WARN] = b.weakIdx; }
    if (hyst(F_OV_CRIT, b.vMax, 4.25f, 4.20f, true, 100, 1000)) { cond |= fbit(F_OV_CRIT); ch[F_OV_CRIT] = b.strongIdx; }
    if (hyst(F_UV_CRIT, openW ? 3.3f : b.vMin, 2.8f, 2.9f, false, 100, 1000)) { cond |= fbit(F_UV_CRIT); ch[F_UV_CRIT] = b.weakIdx; }
    if (hyst(F_OC_CRIT, fabsf(b.currentA), 95.0f, 90.0f, true, 30, 1000)) cond |= fbit(F_OC_CRIT);
    if (debounce(F_OT_CRIT,   b.tMax > 60.0f, 1000)) cond |= fbit(F_OT_CRIT);
    if (debounce(F_DTDT,      b.dtdt > 2.0f, 1000))  cond |= fbit(F_DTDT);
    if (debounce(F_OPEN_WIRE, openW, 100)) { cond |= fbit(F_OPEN_WIRE); ch[F_OPEN_WIRE] = b.weakIdx; }
    if (debounce(F_TSENS,     r1 < 20 || r1 > 4075 || r2 < 20 || r2 > 4075, 500)) cond |= fbit(F_TSENS);
    if (debounce(F_ISO,       b.isoOhmV < 100.0f, 500)) cond |= fbit(F_ISO);
    if (digitalRead(SW_CAN) == LOW || (g_lastOnlineMs && !g_netOnline && (now - g_lastOnlineMs > COMM_TO_MS)))
      cond |= fbit(F_COMM_LOST);

    for (uint8_t i = 0; i < NUM_CELLS; i++) {
      uint8_t f = cellGuard.flags(i);
      if (f & SF_FROZEN) { cond |= fbit(F_ADC_FROZEN); ch[F_ADC_FROZEN] = i; }
      if (f & SF_JUMP)   { cond |= fbit(F_ADC_JUMP);   ch[F_ADC_JUMP]   = i; }
      if (f & SF_RANGE)  { cond |= fbit(F_ADC_RANGE);  ch[F_ADC_RANGE]  = i; }
    }
    // Current sensor guard (channel index NUM_CELLS = current), checked once per cycle
    uint8_t cf = curGuard.flags(0);
    if ((cf & SF_JUMP)  && !(cond & fbit(F_ADC_JUMP)))  { cond |= fbit(F_ADC_JUMP);  ch[F_ADC_JUMP]  = NUM_CELLS; }
    if ((cf & SF_RANGE) && !(cond & fbit(F_ADC_RANGE))) { cond |= fbit(F_ADC_RANGE); ch[F_ADC_RANGE] = NUM_CELLS; }

#if RELAY_HW_FB
    bool auxClosed = (digitalRead(RELAY_FB) == HIGH);
#else
    bool auxClosed = relay.coilMain();
#endif
    bool fbClosed  = inj.weld ? true : inj.stuckOpen ? false
                   : (digitalRead(SW_WELD) == LOW) ? true : auxClosed;
    relay.update(fbClosed, b.vPack, now);
    if (relay.weldFault())  cond |= fbit(F_RELAY_WELD);
    if (relay.stuckFault()) cond |= fbit(F_RELAY_STUCK);
    if (relay.state() == RLY_FAULT) cond |= fbit(F_PRECHARGE);

    fsm.update(now, cond, ch);
    relay.setWant(fsm.wantRelayClosed());

    digitalWrite(K_PRE,  relay.precharging());
    digitalWrite(K_MAIN, relay.coilMain());
    digitalWrite(RELAY_IN, relay.coilMain() ? RELAY_ON_LVL : RELAY_OFF_LVL);

    // LEDs & non-blocking buzzer mapped to FSM
    SystemState st = fsm.state();
    digitalWrite(LED_G, st == ST_NORMAL);
    digitalWrite(LED_Y, st == ST_DEGRADED);
    digitalWrite(LED_R, st == ST_FAILSAFE || (st == ST_SHUTDOWN && ((now / 150) & 1)));
    bool beep = (st == ST_SHUTDOWN && (now % 400 < 200)) || (st == ST_FAILSAFE && (now % 1000 < 150));
    uint16_t want = beep ? (st == ST_SHUTDOWN ? 2200 : 1200) : 0;
    static uint16_t curTone = 0;
    if (want != curTone) { curTone = want; if (want) tone(BUZ, want); else noTone(BUZ); }

    // Cooling fan hysteresis (35 C ON, 32 C OFF)
    static bool fanOn = false;
    if (b.tMax > 35.0f) fanOn = true; else if (b.tMax < 32.0f) fanOn = false;
    analogWrite(FAN, fanOn ? constrain(map((long)b.tMax, 35, 55, 100, 255), 100, 255) : 0);

    //  analytics: risk every cycle, text only at 2 Hz (no heap churn, no String)
    g_risk = (uint8_t)computeRisk(b, fsm);
    if (now - tText >= 500) {
      tText = now;
      char rec[56];
      if (st == ST_SHUTDOWN)      snprintf(rec, sizeof(rec), "Inspect relay weld; hold RST 1s.");
      else if (st == ST_FAILSAFE) snprintf(rec, sizeof(rec), "Isolate %s & ACK.", FAULT_META[fsm.topFault()].name);
      else if (b.imbalanceV > b.thrWarnV) snprintf(rec, sizeof(rec), "Balance cell C%u", b.weakIdx + 1);
      else                        snprintf(rec, sizeof(rec), "System nominal.");
      char sum[sizeof(g_summary)];
      snprintf(sum, sizeof(sum), "%s | SoH:%d%% | Risk:%u | %s", stateName(st), (int)b.soh, (unsigned)g_risk, rec);
      portENTER_CRITICAL(&tMux);
      strlcpy(g_summary, sum, sizeof(g_summary));
      portEXIT_CRITICAL(&tMux);
    }
  }

  // -------- Flicker-Free Display Refresh (4 Hz, instant on Fault) --------
  static bool prevFs = false;
  bool fs = fsm.faultScreenActive();
  if (fs != prevFs || (now - tUi >= DISPLAY_MS)) {
    prevFs = fs; tUi = now;
    display.render(now, fs, bms.info(), fsm, relay, g_netOnline, g_replaying, g_rssi, oq.depth());
  }

  // -------- Event-Driven Telemetry: always enqueue; Core 0 sends --------
  if (now - tTelem >= 500) {
    tTelem = now;
    const BmsInfo& b = bms.info();
    bool heartbeat = (now - tHb >= 30000);
    bool stChanged = (fsm.state() != prevState);
    bool meaningful = stChanged
                   || fabsf(b.imbalanceV - prevImb) > 0.010f
                   || fabsf(b.currentA - prevCur)   > 2.0f
                   || fabsf(b.tMax - prevT)         > 1.0f
                   || fabsf(b.soc - prevSoc)        > 1.0f
                   || (heartbeat && g_netOnline);
    if (meaningful) {
      if (heartbeat) tHb = now;
      prevState = fsm.state(); prevImb = b.imbalanceV;
      prevCur = b.currentA; prevT = b.tMax; prevSoc = b.soc;
      TelemEvent ev{};
      ev.ms = now;
      for (uint8_t i = 0; i < NUM_CELLS; i++) ev.v[i] = b.v[i];
      ev.imbMv = b.imbalanceV * 1000.0f; ev.soc = b.soc; ev.soh = b.soh; ev.cur = b.currentA; ev.tMax = b.tMax;
      ev.state = fsm.state(); ev.relay = relay.state(); ev.weak = b.weakIdx; ev.strong = b.strongIdx;
      ev.risk = g_risk; ev.rssi = g_rssi; ev.queued = 0; ev.crit = stChanged;
      portENTER_CRITICAL(&qMux);
      oq.push(ev);
      portEXIT_CRITICAL(&qMux);
    }
  }

  // -------- Structured Serial Logs --------
  fsm.popLogs();
  if (now - tLog >= 1000) {
    tLog = now;
    const BmsInfo& b = bms.info();
    Serial.printf("{\"t\":%lu,\"state\":\"%s\",\"soc\":%.1f,\"imb_mV\":%.0f,\"risk\":%u,\"q\":%u,\"rssi\":%d}\n",
      (unsigned long)now, stateName(fsm.state()), b.soc, b.imbalanceV * 1000, (unsigned)g_risk, oq.depth(), (int)g_rssi);
  }
}
