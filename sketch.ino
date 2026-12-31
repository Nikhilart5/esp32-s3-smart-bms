// ============================================================================
//  ESP32-S3 Smart BMS — Unified Dual-Core FreeRTOS + int8 TinyML + Blynk
//
//  CORE 1 (edgeTask, Priority 3): 100 Hz deterministic ADC, DebouncedInput,
//    real-dtMs SensorGuard, fault-gated BmsEngine, RelayController, FaultFsm,
//    zero-lag fault-bypass TelemetrySmoother, static-arena int8 TinyMlGatekeeper
//    (with IMB_DRIFT hysteresis + debounce), actuators, Serial CLI, and 1 Hz
//    JSON log. NEVER calls WiFi/Blynk APIs.
//
//  CORE 1 (uiTask, Priority 1): Dedicated SSD1306 I2C OLED engine using
//    dirty-page flushing. Sleeps until woken instantly by BTN_NEXT, relay,
//    state, or fault transitions (or DISPLAY_MS), fully isolated from Blynk.
//
//  CORE 0 (blynkTask, Priority 1): WiFi ("Wokwi-GUEST", ch 6), Blynk.config(),
//    non-blocking reconnect FSM, Core-0 OfflineQueue + metadata-first replay,
//    staggered 1-pin (80 ms burst / 100 ms normal) delta-filtered V0-V20
//    scheduler (V9 inbound button), and rotating 1.5 s idle heartbeat.
//
//  Inter-Core Transfer (100% Lock-Free):
//    Core 1 -> Core 0: 1-slot xQueueOverwrite() mailbox (g_pktQueue)
//    Core 1 -> uiTask: 1-slot xQueueOverwrite() mailbox (g_uiQueue)
//    Core 0 -> Core 1: 4-slot command queue (g_cmdQueue for V9 ACK/RESET)
//    Scalar flags:     single-writer monotonic sequences / aligned volatiles
//
//  Serial CLI (115200, SIM_INJECT=1): f=freeze j=jump s=spike o=open-wire
//    k=stuck-open d=weld n=net-outage z=fault-storm t=tSens x=clear
//  Always active: c=ACK r=RESET p=status h=help
//  Buttons: NEXT (GPIO21) = next OLED page
//           RST  (GPIO47) = short release ACK, hold 1 s = RESET
// ============================================================================

#define BLYNK_TEMPLATE_ID    "TMPLxxxxxxx"
#define BLYNK_TEMPLATE_NAME  "BMS"
#define BLYNK_AUTH_TOKEN     "YourToken"
#define BLYNK_SERVER         "blr1.blynk.cloud"   // Match Blynk Console URL subdomain
#define BLYNK_PORT           80
#define BLYNK_HEARTBEAT      20                   // Seconds
#define BLYNK_TIMEOUT_MS     10000                // Tolerate Wokwi proxy jitter

// ===================== COMPILE-TIME OPTIONS =================================
#define NUM_CELLS            4     // Scale to 8, 12, or 16
#define ENABLE_BLYNK         1     // Set 0 for pure offline Wokwi testing
#define SIM_ADC_DITHER       1     // +/-3 mV dither on noise-free Wokwi ADC
#define SIM_INJECT           1     // Set 0 before flashing real BMS hardware
#define RELAY_HW_FB          1     // 1 = read aux contact RELAY_FB, 0 = coil sim
#define RELAY_ACTIVE_HIGH    1
#define USE_EXTERNAL_TFLM    0     // 0 = built-in int8 MLP, 1 = hook .tflite

#include <WiFi.h>
#if ENABLE_BLYNK
#include <BlynkSimpleEsp32.h>
#endif
#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

// Forward declarations (keeps Arduino auto-prototype ordering clean)
struct BmsInfo;
class FaultFsm;
struct BmsTelemetryPacket;
struct ReplaySample;
struct MlResult;
struct DebouncedInput;
enum FaultSource : uint8_t;
enum FaultId : uint8_t;

// ===================== ESP32-S3 PINOUT ======================================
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

// ===================== CONSTANTS & TIMERS ===================================
static const float    CAP_AH              = 50.0f;
static const float    R0_NEW              = 0.002f;
static const float    EKF_INNOV_MAX_V     = 0.25f;  // Skip EKF correction on sudden bogus dips
static const float    EKF_IMB_GATE_V      = 0.50f;  // Skip EKF correction when imbalance > 500 mV
static const float    EKF_P_MAX           = 0.05f;  // Prevent covariance blow-up during long holds
static const uint32_t SAMPLE_MS           = 10;     // Core 1 (edgeTask): 100 Hz control loop
static const uint32_t DISPLAY_MS          = 200;    // Core 1 (uiTask): 5 Hz OLED refresh
static const uint32_t PAGE_MS             = 8000;   // Auto-rotate OLED every 8 s
static const uint32_t FROZEN_MS           = 2500;   // Frozen ADC timeout
static const uint32_t JUMP_HOLD_MS        = 1000;   // JUMP flag hold time
static const uint32_t COMM_TO_MS          = 10000;  // Comm-loss timeout
static const uint32_t RISK_WIN_MS         = 60000;  // 60 s rolling risk window
static const uint32_t TX_BURST_MS         = 80;     // 1 pin / 80 ms (burst/replay)
static const uint32_t TX_NORMAL_MS        = 100;    // 1 pin / 100 ms (normal)
static const uint32_t HB_ROTATE_MS        = 1500;   // Rotate 1 pin / 1.5 s (full 30 s sync)
static const uint32_t BLYNK_CONNECT_TO_MS = 2500;   // Keeps Core 0 responsive
static const uint32_t LOG_PERIOD_MS       = 1000;   // Strictly 1 Hz Serial log
static const uint32_t BTN_DEBOUNCE_MS     = 30;     // Pushbutton debounce
static const uint32_t RST_HOLD_MS         = 1000;   // Total press hold for RESET
static const uint32_t RLY_DEBOUNCE_MS     = 40;     // Weld / relay aux contact debounce
static const uint32_t CAN_DEBOUNCE_MS     = 100;    // CAN loss switch debounce
static const uint8_t  QUEUE_CAP           = 24;     // Core-0 offline replay FIFO (matches V13 max)
static const uint8_t  LOG_CAP             = 32;     // FSM event ring buffer (burst headroom)
static const uint8_t  MAX_ACK_RETRIES     = 3;

// ===================== ENUMS & METADATA =====================================
enum FaultSource : uint8_t { SRC_NONE, SRC_CELL, SRC_THERM, SRC_RELAY, SRC_ADC, SRC_COMM };
enum FaultId : uint8_t {
  F_NONE, F_OV_WARN, F_UV_WARN, F_OV_CRIT, F_UV_CRIT, F_OC_CRIT,
  F_OT_CRIT, F_DTDT, F_OPEN_WIRE, F_TSENS, F_ISO,
  F_ADC_FROZEN, F_ADC_JUMP, F_ADC_RANGE,
  F_RELAY_WELD, F_RELAY_STUCK, F_PRECHARGE, F_COMM_LOST, F_IMBALANCE,
  F_OT_WARN, F_UT_CHG,
  F_COUNT
};
enum SystemState : uint8_t { ST_NORMAL, ST_DEGRADED, ST_FAILSAFE, ST_SHUTDOWN };
enum RelayState  : uint8_t { RLY_OPEN, RLY_PRECHARGE, RLY_CLOSED, RLY_FAULT };
enum Trend       : uint8_t { TREND_FLAT, TREND_RISING, TREND_FALLING };
enum MlClass     : uint8_t { ML_NOMINAL = 0, ML_IMB_DRIFT = 1, ML_THERMAL = 2, ML_SENSOR = 3, ML_CRITICAL = 4 };
enum CmdId       : uint8_t { CMD_NONE = 0, CMD_ACK = 1, CMD_RESET = 2, CMD_REMOTE_BTN = 3 };
enum FsmEvent    : uint8_t {
  EV_NONE, EV_FAULT_SET, EV_FAULT_CLR, EV_ACK, EV_RESET, EV_STATE, EV_RELAY
};
enum FsmOutcome  : uint8_t {
  OUT_NONE,
  OUT_ACK_VERIFYING, OUT_ACK_RETRY_FAIL, OUT_ACK_ESCALATED, OUT_ACK_IGNORED,
  OUT_RST_CLEARED,   OUT_RST_BLOCKED,    OUT_RST_IGNORED
};
enum NetState    : uint8_t {
  NET_OUTAGE, NET_WIFI_CONNECTING, NET_WIFI_WAIT, NET_BLYNK_CONNECTING, NET_ONLINE
};

struct FaultMeta { const char* name; FaultSource src; uint8_t severity; };
static const FaultMeta FAULT_META[F_COUNT] = {
  {"NONE",        SRC_NONE,  0},
  {"OV_WARN",     SRC_CELL,  1}, {"UV_WARN",     SRC_CELL,  1},
  {"OV_CRIT",     SRC_CELL,  2}, {"UV_CRIT",     SRC_CELL,  2},
  {"OC_CRIT",     SRC_CELL,  2}, {"OT_CRIT",     SRC_THERM, 2},
  {"DTDT_HIGH",   SRC_THERM, 2}, {"OPEN_WIRE",   SRC_CELL,  2},
  {"TEMP_SENS",   SRC_ADC,   2}, {"ISO_LOW",     SRC_CELL,  2},
  {"ADC_FROZEN",  SRC_ADC,   2}, {"ADC_JUMP",    SRC_ADC,   1},
  {"ADC_RANGE",   SRC_ADC,   2}, {"RELAY_WELD",  SRC_RELAY, 3},
  {"RELAY_STUCK", SRC_RELAY, 2}, {"PRECHG_TO",   SRC_RELAY, 2},
  {"COMM_LOST",   SRC_COMM,  1}, {"IMBALANCE",   SRC_CELL,  1},
  {"OT_WARN",     SRC_THERM, 1}, {"UT_CHG",      SRC_THERM, 2}
};

// ===================== BOUNCE-FREE INPUT DEBOUNCER ==========================
struct DebouncedInput {
  bool stable = false, cand = false, rose = false, fell = false;
  uint32_t sinceMs = 0;

  void begin(bool initActive, uint32_t now) {
    stable = cand = initActive;
    sinceMs = now;
    rose = fell = false;
  }

  bool update(bool rawActive, uint32_t debounceMs, uint32_t now) {
    rose = fell = false;
    if (rawActive != cand) {
      cand = rawActive;
      sinceMs = now;
    } else if (cand != stable && (uint32_t)(now - sinceMs) >= debounceMs) {
      stable = cand;
      if (stable) rose = true;
      else        fell = true;
    }
    return stable;
  }
};

static const char* stateName(uint8_t s) {
  static const char* n[] = {"NORMAL", "DEGRADED", "FAILSAFE", "SHUTDOWN"};
  return s < 4 ? n[s] : "?";
}
static const char* stateColor(uint8_t s) {
  static const char* c[] = {"#00E676", "#FFD600", "#FF6D00", "#D50000"};
  return s < 4 ? c[s] : "#9E9E9E";
}
static const char* relayName(uint8_t r) {
  static const char* n[] = {"OPEN", "PRECHG", "CLOSED", "FAULT"};
  return r < 4 ? n[r] : "?";
}
static const char* srcName(FaultSource s) {
  static const char* n[] = {"NONE", "CELL", "THERM", "RELAY", "ADC", "COMM"};
  return s < 6 ? n[s] : "?";
}
static const char* outcomeName(uint8_t o) {
  static const char* n[] = {
    "NONE", "VERIFYING", "RETRY_FAIL", "ESCALATED", "IGNORED",
    "CLEARED", "BLOCKED", "IGNORED"
  };
  return o < 8 ? n[o] : "?";
}
static const char* mlClassName(uint8_t c) {
  static const char* n[] = {"NOMINAL", "IMB_DRIFT", "THERMAL", "SENSOR", "CRITICAL"};
  return c < 5 ? n[c] : "?";
}
static const char* rssiClass(int rssi, bool wifiUp) {
  if (!wifiUp || rssi <= -100) return "NONE";
  if (rssi >= -67) return "GOOD";
  if (rssi >= -80) return "FAIR";
  return "POOR";
}
static inline uint32_t fbit(FaultId id) { return 1UL << id; }

// ===================== INTER-CORE PACKETS (LOCK-FREE MAILBOX) ===============
struct BmsTelemetryPacket {
  uint32_t ms, seq, activeMask, faultCount, burstSeq;
  float    v[NUM_CELLS];          // Smoothed voltages (bypassed on active fault)
  float    rawVMin, rawVMax;
  float    vPack, imbMv, imbSlopeMvS, thrWarnV;
  float    currentA, t1, t2, tMax, dtdt, isoOhmV;
  float    soc, soh, dcl, ccl;
  uint16_t balMask;
  uint8_t  sysState, rlyState, topFault, topCh, weakIdx, strongIdx;
  uint8_t  risk, trend, faultOverride, ackRetries;
  uint8_t  mlClass, mlConf;       // V18 (0..4), V19 (0..100 %)
  int16_t  mlScore;               // Winning int8-network logit margin
  char     summary[112];          // V15
  char     faultHist[64];         // V17
  char     derating[32];          // V20 ("DCL:100|CCL:50|ISO:500")
};

struct ReplaySample {
  uint32_t ms;
  float    v[NUM_CELLS], cur, tMax, soc, soh, imbMv;
  uint8_t  sysState, rlyState, weakIdx, strongIdx, risk, mlClass, mlConf, crit;
  int      rssi;
};

// ===================== STATICALLY ALLOCATED TINYML ARENA (CORE 1) ===========
// Zero heap allocation; 16-byte aligned in SRAM for ESP32-S3 vector readiness.
// Layout inside g_mlArena:
//   [0..7]   int8_t  x_q[7]      (input tensor)
//   [16..23] int8_t  h_q[8]      (hidden ReLU activations)
//   [32..51] int32_t logits[5]   (output logits)
static constexpr size_t ML_ARENA_BYTES = 1024;
alignas(16) static uint8_t g_mlArena[ML_ARENA_BYTES];

struct MlResult {
  uint8_t classId;
  uint8_t confPct;
  int16_t margin;
};

class TinyMlGatekeeper {
public:
  static constexpr uint8_t IN_DIM            = 7;
  static constexpr uint8_t HID_DIM           = 8;
  static constexpr uint8_t OUT_DIM           = 5;
  static constexpr float   ML_IMB_ENTER_MV   = 45.0f;
  static constexpr float   ML_IMB_EXIT_MV    = 30.0f;
  static constexpr uint8_t ML_DEBOUNCE_TICKS = 10; // 10 * 50 ms = 500 ms @ 20 Hz

  void begin() {
    memset(g_mlArena, 0, sizeof(g_mlArena));
    x_         = reinterpret_cast<int8_t*>(&g_mlArena[0]);
    h_         = reinterpret_cast<int8_t*>(&g_mlArena[16]);
    logits_    = reinterpret_cast<int32_t*>(&g_mlArena[32]);
    stableCls_ = ML_NOMINAL;
    candCls_   = ML_NOMINAL;
    candTicks_ = 0;
#if USE_EXTERNAL_TFLM
    // Real ESP32-S3 drop-in: initialize tflite::MicroInterpreter with g_mlArena
#endif
  }

  MlResult infer(float imbMv, float tMaxC, float dtdt, float vMin, float vMax,
                 float curA, uint8_t sensAnomScore, bool critFaultActive) {
#if USE_EXTERNAL_TFLM
    // Hook exported int8 .tflite / Edge Impulse model invocation here
#endif
    // 1. Symmetric int8 quantization; thermal/dTdt clamped >= 0 so cold readings
    //    never inflate ML_NOMINAL confidence
    x_[0] = q8((int32_t)lroundf(imbMv), 0, 127);
    x_[1] = q8((int32_t)lroundf((tMaxC - 30.0f) * 3.0f), 0, 127);
    x_[2] = q8((int32_t)lroundf(dtdt * 40.0f), 0, 127);
    float over  = vMax > 4.10f ? (vMax - 4.10f) : 0.0f;
    float under = vMin < 3.10f ? (3.10f - vMin) : 0.0f;
    float vdev  = (over > under ? over : under) * 300.0f;
    x_[3] = q8((int32_t)lroundf(vdev), 0, 127);
    float curEx = fabsf(curA) > 60.0f ? (fabsf(curA) - 60.0f) * 3.0f : 0.0f;
    x_[4] = q8((int32_t)lroundf(curEx), 0, 127);
    x_[5] = q8((int32_t)lroundf(sensAnomScore), 0, 127);
    x_[6] = critFaultActive ? (int8_t)110 : (int8_t)0;

    // 2. Hidden layer: int8 MAC -> int32 accumulator -> requant (>>6) + ReLU
    //    B1[1] = -1200 triggers ML_IMB_DRIFT at ~36 mV (aligned with 30 mV warn)
    static const int8_t W1[HID_DIM][IN_DIM] = {
      {-36, -24, -24, -36, -28, -40, -56}, // h0: nominal baseline
      { 64,   0,   0,  16,   0,   0, -20}, // h1: imbalance drift
      { 12,   0,   0,  64,   0,   0,   0}, // h2: voltage margin
      {  0,  64,  24,   0,   0,   0,   0}, // h3: elevated temp
      {  0,  16,  64,   0,   0,   0,   0}, // h4: rapid dT/dt
      {  0,   0,   0,   0,  64,   0,   0}, // h5: overcurrent margin
      {  0,   0,   0,   0,   0,  64,   0}, // h6: sensor spike/jump/freeze
      {  0,  10,  16,  24,  24,  10,  64}  // h7: critical fault latch
    };
    static const int32_t B1[HID_DIM] = {
      2800, -1200, -700, -2400, -1400, -1200, -1000, -2800
    };

    for (uint8_t j = 0; j < HID_DIM; j++) {
      int32_t acc = B1[j];
      for (uint8_t i = 0; i < IN_DIM; i++) {
        acc += (int32_t)W1[j][i] * (int32_t)x_[i];
      }
      int32_t rq = acc >> 6;
      h_[j] = (rq <= 0) ? 0 : (rq > 127 ? 127 : (int8_t)rq);
    }

    // 3. Output logits: int8 MAC -> int32 accumulator
    static const int8_t W2[OUT_DIM][HID_DIM] = {
      { 72, -48, -40, -48, -48, -48, -48, -96}, // ML_NOMINAL
      {-16,  80,  32,   0,   0,   0,   0, -40}, // ML_IMB_DRIFT
      {-16,   0,   0,  80,  72,  24,   0, -40}, // ML_THERMAL
      {-16,   0,   0,   0,   0,   0,  88, -32}, // ML_SENSOR
      {-32,   0,  48,  20,  24,  56,  12,  96}  // ML_CRITICAL
    };
    static const int32_t B2[OUT_DIM] = {0, -100, -100, -100, -200};

    uint8_t best = 0;
    int32_t maxLogit = -2147483647, secondLogit = -2147483647;
    for (uint8_t c = 0; c < OUT_DIM; c++) {
      int32_t acc = B2[c];
      for (uint8_t j = 0; j < HID_DIM; j++) {
        acc += (int32_t)W2[c][j] * (int32_t)h_[j];
      }
      logits_[c] = acc;
      if (acc > maxLogit) {
        secondLogit = maxLogit;
        maxLogit = acc;
        best = c;
      } else if (acc > secondLogit) {
        secondLogit = acc;
      }
    }

    // 4. Softmax denominator across all classes
    float denom = 0.0f;
    for (uint8_t c = 0; c < OUT_DIM; c++) {
      float z = (float)(logits_[c] - maxLogit) / 600.0f;
      if (z < -12.0f) z = -12.0f;
      denom += expf(z);
    }

    // 5. Hysteresis + 500 ms debounce ONLY between NOMINAL <-> IMB_DRIFT;
    //    instant enter AND exit for THERMAL / SENSOR / CRITICAL (fixes CRITICAL(0%))
    bool chattPair = (best == ML_NOMINAL || best == ML_IMB_DRIFT) &&
                     (stableCls_ == ML_NOMINAL || stableCls_ == ML_IMB_DRIFT);
    if (!chattPair) {
      stableCls_ = best;
      candCls_   = best;
      candTicks_ = 0;
    } else {
      uint8_t filtCls = best;
      if (filtCls == ML_IMB_DRIFT && stableCls_ == ML_NOMINAL &&
          imbMv < ML_IMB_ENTER_MV && vMax <= 4.10f && vMin >= 3.10f) {
        filtCls = ML_NOMINAL;
      } else if (filtCls == ML_NOMINAL && stableCls_ == ML_IMB_DRIFT &&
                 imbMv > ML_IMB_EXIT_MV) {
        filtCls = ML_IMB_DRIFT;
      }

      if (filtCls == stableCls_) {
        candCls_   = filtCls;
        candTicks_ = 0;
      } else if (filtCls == candCls_) {
        if (++candTicks_ >= ML_DEBOUNCE_TICKS) {
          stableCls_ = filtCls;
          candTicks_ = 0;
        }
      } else {
        candCls_   = filtCls;
        candTicks_ = 1;
      }
    }

    float zWin = (float)(logits_[stableCls_] - maxLogit) / 600.0f;
    if (zWin < -12.0f) zWin = -12.0f;
    int conf = (int)lroundf(100.0f * expf(zWin) / denom);
    if (conf < 0) conf = 0;
    if (conf > 100) conf = 100;

    int32_t margin = (maxLogit - secondLogit) >> 4;
    if (margin > 32767) margin = 32767;
    if (margin < -32768) margin = -32768;

    return {stableCls_, (uint8_t)conf, (int16_t)margin};
  }

private:
  int8_t*  x_ = nullptr;
  int8_t*  h_ = nullptr;
  int32_t* logits_ = nullptr;
  uint8_t  stableCls_ = ML_NOMINAL, candCls_ = ML_NOMINAL, candTicks_ = 0;

  static inline int8_t q8(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) return (int8_t)lo;
    if (v > hi) return (int8_t)hi;
    return (int8_t)v;
  }
};

// ===================== SYMMETRIC TELEMETRY SMOOTHER (CORE 1) ================
// Median-of-3 + adaptive EMA with zero DC bias. Passes raw immediately when
// bypass == true (active fault/open-wire) so dashboards see zero med3 lag.
struct TelemetrySmoother {
  static constexpr uint8_t MAX_CH = NUM_CELLS + 6;
  float h[MAX_CH][3]{};
  float ema[MAX_CH]{};
  bool  init[MAX_CH]{};

  static inline float med3(float a, float b, float c) {
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    return a > b ? a : b;
  }

  float update(uint8_t ch, float raw, float fastThr, bool bypass = false) {
    if (ch >= MAX_CH || !isfinite(raw)) return raw;
    if (!init[ch] || bypass) {
      h[ch][0] = h[ch][1] = h[ch][2] = ema[ch] = raw;
      init[ch] = true;
      return raw;
    }
    h[ch][0] = h[ch][1];
    h[ch][1] = h[ch][2];
    h[ch][2] = raw;
    float m = med3(h[ch][0], h[ch][1], h[ch][2]);
    float alpha = (fabsf(m - ema[ch]) > fastThr) ? 0.80f : 0.50f;
    ema[ch] += alpha * (m - ema[ch]);
    return ema[ch];
  }
};

// ===================== MODULAR BMS ENGINE ===================================
struct BmsInfo {
  float v[NUM_CELLS], vMin, vMax, vPack, imbalanceV, imbSlopeMvS, thrWarnV;
  float currentA, t1, t2, tMax, dtdt, isoOhmV;
  float soc, soh, dcl, ccl;
  uint8_t weakIdx, strongIdx;
  uint16_t balMask;
  Trend trend;
};

class BmsEngine {
public:
  void begin(float initV, uint32_t now) {
    soc_ = socFromV(initV);
    soh_ = 100.0f;
    P_ = 0.05f;
    prevImb_ = 0.0f;
    prevGoodT_ = 25.0f;
    tInit_ = false;
    for (int i = 0; i < 5; i++) tHist_[i] = 25.0f;
    tIdx_ = 0; last1s_ = now; vPrev_ = initV; iPrev_ = 0.0f;
    info_.soc = soc_ * 100.0f;
    info_.soh = soh_;
  }

  const BmsInfo& update(const float* v, float I, float t1, float t2,
                        float iso, uint32_t now, uint32_t dtMs,
                        bool voltSensFault = false, bool tempSensFault = false,
                        bool t1Ok = true, bool t2Ok = true, bool rangeFault = false) {
    // Exclude faulted NTC channels so bogus values (e.g. 330.7 C) never pollute tMax/dTdt
    float effT1 = t1Ok ? t1 : (t2Ok ? t2 : prevGoodT_);
    float effT2 = t2Ok ? t2 : (t1Ok ? t1 : prevGoodT_);
    info_.currentA = I; info_.t1 = effT1; info_.t2 = effT2;
    info_.tMax = max(effT1, effT2); info_.isoOhmV = iso;
    if (!tempSensFault) {
      prevGoodT_ = info_.tMax;
      if (!tInit_) { for (int k = 0; k < 5; k++) tHist_[k] = info_.tMax; tInit_ = true; }
    }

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

    float cRate = fabsf(I) / CAP_AH;
    float baseThr = (info_.soc < 20.0f || info_.soc > 90.0f) ? 0.050f : 0.030f;
    info_.thrWarnV = baseThr + min(0.040f, cRate * 0.025f);

    // Standard BMS convention: +I = discharge, -I = charge
    // Drift-free Coulomb counting + fault-gated EKF update using real elapsed dtMs
    float avgV = sum / NUM_CELLS;
    float s = soc_ - I * (dtMs * 0.001f) / (CAP_AH * 3600.0f);
    P_ = min(P_ + 1e-7f * ((float)dtMs / (float)SAMPLE_MS), EKF_P_MAX);
    float innov = avgV - (ocv(s) - I * R0_NEW);
    if (!voltSensFault && isfinite(avgV) && info_.imbalanceV <= EKF_IMB_GATE_V &&
        isfinite(innov) && fabsf(innov) <= EKF_INNOV_MAX_V) {
      float H = max((ocv(s + 0.01f) - ocv(s - 0.01f)) / 0.02f, 1e-4f);
      float K = P_ * H / (H * P_ * H + 0.5f);
      s += K * innov;
      P_ *= (1.0f - K * H);
    }
    soc_ = constrain(s, 0.0f, 1.0f);
    info_.soc = soc_ * 100.0f;

    if ((uint32_t)(now - last1s_) >= 1000) {
      float dt = (uint32_t)(now - last1s_) * 0.001f;
      last1s_ = now;
      if (!tempSensFault) {
        info_.dtdt = (info_.tMax - tHist_[tIdx_]) / 5.0f;
        tHist_[tIdx_] = info_.tMax;
        tIdx_ = (tIdx_ + 1) % 5;
      } else {
        info_.dtdt = 0.0f;
      }

      float slope = ((info_.imbalanceV - prevImb_) * 1000.0f) / max(0.5f, dt);
      info_.imbSlopeMvS = 0.6f * info_.imbSlopeMvS + 0.4f * slope;
      prevImb_ = info_.imbalanceV;
      info_.trend = info_.imbSlopeMvS > 2.0f ? TREND_RISING :
                    info_.imbSlopeMvS < -2.0f ? TREND_FALLING : TREND_FLAT;

      if (!voltSensFault) {
        float dI = I - iPrev_, dV = avgV - vPrev_;
        if (fabsf(dI) > 15.0f) {
          float r = -dV / dI;
          if (r > 0.001f && r < 0.015f)
            soh_ = 0.9f * soh_ + 0.1f * constrain(100.0f - (r / R0_NEW - 1.0f) * 20.0f, 0.0f, 100.0f);
        }
        iPrev_ = I; vPrev_ = avgV;
      }
    }
    info_.soh = soh_;

    float d = 100.0f * min(derate(info_.tMax, 45.0f, 60.0f), derate(-vmin, -3.2f, -2.8f));
    float c = 50.0f  * min(derate(info_.tMax, 40.0f, 45.0f), derate(vmax, 4.1f, 4.2f));
    if (tempSensFault || rangeFault) { d = 0.0f; c = 0.0f; }
    else if (min(effT1, effT2) < 0.0f) { c = 0.0f; }
    info_.dcl = d; info_.ccl = c;

    uint16_t bm = 0;
    if (!voltSensFault && !tempSensFault && fabsf(I) <= 1.0f &&
        info_.tMax < 55.0f && info_.imbalanceV > info_.thrWarnV) {
      for (uint8_t i = 0; i < NUM_CELLS; i++)
        if (v[i] > 3.6f && v[i] > vmin + 0.015f) bm |= (1u << i);
    }
    info_.balMask = bm;
    return info_;
  }

  const BmsInfo& info() const { return info_; }

private:
  BmsInfo info_{};
  float soc_ = 0.5f, soh_ = 100.0f, P_ = 0.05f, prevImb_ = 0, vPrev_ = 0, iPrev_ = 0;
  float prevGoodT_ = 25.0f;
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
    return T[i] + (T[i + 1] - T[i]) * (s * 10 - i);
  }
  static float socFromV(float v) {
    float lo = 0, hi = 1;
    for (int k = 0; k < 16; k++) { float m = 0.5f * (lo + hi); if (ocv(m) < v) lo = m; else hi = m; }
    return lo;
  }
};

// ===================== SENSOR GUARD (Windowed + Cross-Channel) ==============
enum SensorFlag : uint8_t { SF_NONE = 0, SF_FROZEN = 1, SF_JUMP = 2, SF_RANGE = 4 };

class SensorGuard {
public:
  static const uint8_t W = 8;

  void begin(uint8_t n, float lo, float hi, float jumpThr, float eps,
             uint32_t frozenMs, bool holdOnJump = true) {
    n_ = n; lo_ = lo; hi_ = hi; jumpThr_ = jumpThr; eps_ = eps;
    frozenMs_ = frozenMs; holdOnJump_ = holdOnJump;
    memset(flags_, 0, sizeof(flags_));
    memset(sameMs_, 0, sizeof(sameMs_));
    memset(spikeCnt_, 0, sizeof(spikeCnt_));
    memset(jumpHold_, 0, sizeof(jumpHold_));
    memset(win_, 0, sizeof(win_));
    memset(wIdx_, 0, sizeof(wIdx_));
    init_ = false; noiseRej_ = 0;
  }

  void update(const float* raw, float* clean, uint32_t dtMs, bool isLoadStep = false) {
    if (!init_) {
      for (uint8_t i = 0; i < n_; i++) {
        flags_[i] = SF_NONE;
        last_[i] = raw[i];
        clean[i] = raw[i];
        for (uint8_t k = 0; k < W; k++) win_[i][k] = raw[i];
      }
      init_ = true;
      return;
    }

    float diff[NUM_CELLS]{}, effThr[NUM_CELLS]{};
    uint8_t posJumps = 0, negJumps = 0;

    for (uint8_t i = 0; i < n_; i++) {
      flags_[i] = SF_NONE;
      if (jumpHold_[i]) {
        flags_[i] |= SF_JUMP;
        jumpHold_[i] = (jumpHold_[i] > dtMs) ? (jumpHold_[i] - dtMs) : 0;
      }
      if (raw[i] < lo_ || raw[i] > hi_) flags_[i] |= SF_RANGE;

      float mean = 0.0f;
      for (uint8_t k = 0; k < W; k++) mean += win_[i][k];
      mean /= W;
      float var = 0.0f;
      for (uint8_t k = 0; k < W; k++) { float d = win_[i][k] - mean; var += d * d; }
      float sigma = sqrtf(var / W);
      effThr[i] = max(jumpThr_, 4.0f * sigma);

      diff[i] = raw[i] - last_[i];
      if (diff[i] > effThr[i]) posJumps++;
      else if (diff[i] < -effThr[i]) negJumps++;
    }

    for (uint8_t i = 0; i < n_; i++) {
      float absDiff = fabsf(diff[i]);
      if (absDiff > effThr[i]) {
        bool corrStep = (n_ >= 2) &&
                        ((posJumps >= 2 && diff[i] > effThr[i]) ||
                         (negJumps >= 2 && diff[i] < -effThr[i]));
        if (!isLoadStep && !corrStep) {
          if (spikeCnt_[i] < 3) {
            spikeCnt_[i]++;
            noiseRej_++;
            clean[i] = last_[i];
            continue;
          }
          // Out-of-range / open-wire holds flag SF_RANGE cleanly without setting SF_JUMP
          if (holdOnJump_ && (raw[i] < 0.5f || raw[i] > 4.45f)) {
            flags_[i] |= SF_RANGE;
            clean[i] = last_[i];
            continue;
          }
          flags_[i] |= SF_JUMP;
          jumpHold_[i] = JUMP_HOLD_MS;
          for (uint8_t k = 0; k < W; k++) win_[i][k] = raw[i];
        }
      }
      spikeCnt_[i] = 0;

      if (absDiff < eps_) {
        sameMs_[i] += dtMs;
        if (sameMs_[i] >= frozenMs_) flags_[i] |= SF_FROZEN;
      } else {
        sameMs_[i] = 0;
      }
      last_[i] = raw[i];
      clean[i] = raw[i];
      win_[i][wIdx_[i]] = raw[i];
      wIdx_[i] = (wIdx_[i] + 1) % W;
    }
  }

  uint8_t  flags(uint8_t i) const { return i < n_ ? flags_[i] : 0; }
  uint32_t noiseRejected() const { return noiseRej_; }

private:
  uint8_t  n_ = 0, flags_[NUM_CELLS]{}, spikeCnt_[NUM_CELLS]{}, wIdx_[NUM_CELLS]{};
  float    lo_ = 0, hi_ = 5, jumpThr_ = 0.35f, eps_ = 0.002f;
  float    last_[NUM_CELLS]{}, win_[NUM_CELLS][W]{};
  uint32_t frozenMs_ = 2500, sameMs_[NUM_CELLS]{}, jumpHold_[NUM_CELLS]{}, noiseRej_ = 0;
  bool     init_ = false, holdOnJump_ = true;
};

// ===================== NON-BLOCKING RELAY CONTROLLER ========================
class RelayController {
public:
  void begin(uint32_t now) {
    st_ = RLY_OPEN; stMs_ = now; want_ = true; weld_ = false; stuck_ = false; busV_ = 0.0f;
  }
  void setWant(bool w) { want_ = w; }
  RelayState state() const { return st_; }
  bool precharging() const { return st_ == RLY_PRECHARGE; }
  bool coilMain() const { return st_ == RLY_CLOSED; }
  bool weldFault() const { return weld_; }
  bool stuckFault() const { return stuck_; }

  void update(bool fbClosed, float vPack, uint32_t now, uint32_t dtMs) {
    weld_  = (st_ == RLY_OPEN   && (uint32_t)(now - stMs_) > 400 && fbClosed);
    stuck_ = (st_ == RLY_CLOSED && (uint32_t)(now - stMs_) > 150 && !fbClosed);

    RelayState next = st_;
    if (!want_) {
      next = RLY_OPEN;
    } else if (st_ == RLY_OPEN && (uint32_t)(now - stMs_) >= 1000) {
      next = RLY_PRECHARGE; busV_ = 0.0f;
    } else if (st_ == RLY_PRECHARGE) {
      busV_ += (vPack - busV_) * (dtMs * 0.001f) / 0.3f;
      if (busV_ >= 0.95f * max(vPack, 1.0f)) next = RLY_CLOSED;
      else if ((uint32_t)(now - stMs_) >= 2500) next = RLY_FAULT;
    }
    if (next != st_) { st_ = next; stMs_ = now; }
  }

private:
  RelayState st_ = RLY_OPEN;
  uint32_t stMs_ = 0;
  bool want_ = true, weld_ = false, stuck_ = false;
  float busV_ = 0.0f;
};

// ===================== TABLE-DRIVEN DETERMINISTIC FAULT FSM =================
struct TransitionLog {
  uint32_t ms;
  FsmEvent ev;
  FsmOutcome out;
  uint8_t from, to, faultId, ch;
};

struct FsmRule {
  SystemState from;
  uint8_t minSev, maxSev;
  bool reqAck, reqRst;
  SystemState to;
};

static const FsmRule TRANS_TABLE[] = {
  {ST_NORMAL,   3, 3, false, false, ST_SHUTDOWN},
  {ST_DEGRADED, 3, 3, false, false, ST_SHUTDOWN},
  {ST_FAILSAFE, 3, 3, false, false, ST_SHUTDOWN},
  {ST_NORMAL,   2, 2, false, false, ST_FAILSAFE},
  {ST_DEGRADED, 2, 2, false, false, ST_FAILSAFE},
  {ST_NORMAL,   1, 1, false, false, ST_DEGRADED},
  {ST_DEGRADED, 0, 0, false, false, ST_NORMAL},
  {ST_FAILSAFE, 0, 1, true,  false, ST_DEGRADED},
  {ST_SHUTDOWN, 0, 1, false, true,  ST_FAILSAFE},
};

class FaultFsm {
public:
  void begin() {
    st_ = ST_NORMAL; active_ = 0; latched_ = 0; prevCond_ = 0;
    faultCount_ = 0; transitions_ = 0;
    recoveryOkMs_ = 0; verifying_ = false; clrSet_ = false; ackRetries_ = 0;
    logHead_ = logTail_ = 0;
    fHistHead_ = fHistCount_ = fTimeHead_ = 0;
    memset(fTimes_, 0, sizeof(fTimes_));
    memset(fHistIds_, 0, sizeof(fHistIds_));
    memset(ch_, 0, sizeof(ch_));
  }

  void logRelay(uint32_t ms, uint8_t from, uint8_t to) {
    logEvent(ms, EV_RELAY, OUT_NONE, from, to, F_NONE, 0);
  }

  SystemState state() const { return st_; }
  uint32_t activeMask() const { return active_; }
  uint32_t faultCount() const { return faultCount_; }
  uint8_t  ackRetries() const { return ackRetries_; }
  bool wantRelayClosed() const { return st_ == ST_NORMAL || st_ == ST_DEGRADED; }
  bool faultScreenActive() const { return st_ == ST_FAILSAFE || st_ == ST_SHUTDOWN; }

  uint32_t recentFaults(uint32_t now, uint32_t windowMs) const {
    uint32_t c = 0;
    for (uint8_t i = 0; i < 16; i++)
      if (fTimes_[i] != 0 && ((uint32_t)(now - fTimes_[i]) <= windowMs)) c++;
    return c;
  }

  void formatHistory(char* out, size_t len) const {
    if (fHistCount_ == 0) { strlcpy(out, "NONE", len); return; }
    out[0] = '\0';
    uint8_t n = min(fHistCount_, (uint8_t)4);
    for (uint8_t k = 0; k < n; k++) {
      uint8_t idx = (fHistHead_ + 8 - 1 - k) % 8;
      if (k > 0) strlcat(out, ",", len);
      strlcat(out, FAULT_META[fHistIds_[idx]].name, len);
    }
  }

  uint8_t topFault() const {
    uint32_t m = active_ | latched_;
    int best = -1; uint8_t bestSev = 0;
    for (uint8_t i = 0; i < F_COUNT; i++)
      if ((m & (1UL << i)) && FAULT_META[i].severity >= bestSev) {
        bestSev = FAULT_META[i].severity;
        best = i;
      }
    return best < 0 ? (uint8_t)F_NONE : (uint8_t)best;
  }
  uint8_t topChannel() const { return ch_[topFault()]; }

  // Called strictly on Core 1 — zero mutexes required
  void update(uint32_t now, uint32_t condMask, const uint8_t* ch, bool ack, bool rst) {
    active_ = condMask;
    uint32_t newlySet = condMask & ~prevCond_;
    uint32_t newlyClr = prevCond_ & ~condMask;
    prevCond_ = condMask;

    uint8_t maxSev = 0;
    for (uint8_t i = 0; i < F_COUNT; i++) {
      if (newlySet & (1UL << i)) {
        faultCount_++;
        fTimes_[fTimeHead_] = now ? now : 1;
        fTimeHead_ = (fTimeHead_ + 1) % 16;
        fHistIds_[fHistHead_] = i;
        fHistHead_ = (fHistHead_ + 1) % 8;
        if (fHistCount_ < 8) fHistCount_++;
        ch_[i] = ch[i];
        logEvent(now, EV_FAULT_SET, OUT_NONE, st_, st_, i, ch[i]);
      }
      if (newlyClr & (1UL << i)) {
        logEvent(now, EV_FAULT_CLR, OUT_NONE, st_, st_, i, ch[i]);
      }
      if (condMask & (1UL << i)) {
        ch_[i] = ch[i];
        if (FAULT_META[i].severity >= 2) latched_ |= (1UL << i);
        if (FAULT_META[i].severity > maxSev) maxSev = FAULT_META[i].severity;
      }
    }

    uint8_t fidPre = topFault();
    uint8_t chPre  = ch_[fidPre];
    SystemState next = st_;
    if (st_ == ST_DEGRADED && maxSev > 0) clrSet_ = false;
    if (st_ == ST_FAILSAFE && maxSev >= 2) verifying_ = false;

    for (size_t r = 0; r < sizeof(TRANS_TABLE) / sizeof(TRANS_TABLE[0]); r++) {
      const FsmRule& rule = TRANS_TABLE[r];
      if (rule.from != st_ || maxSev < rule.minSev || maxSev > rule.maxSev) continue;

      if (st_ == ST_DEGRADED && rule.to == ST_NORMAL) {
        if (!clrSet_) { clrSet_ = true; clrMs_ = now; }
        if ((uint32_t)(now - clrMs_) >= 5000) { next = ST_NORMAL; ackRetries_ = 0; }
        break;
      } else if (st_ == ST_FAILSAFE && rule.reqAck) {
        if (ack && !verifying_) { verifying_ = true; recoveryOkMs_ = now; }
        if (verifying_ && ((uint32_t)(now - recoveryOkMs_) >= 1000)) {
          latched_ = 0; verifying_ = false; ackRetries_ = 0; next = ST_DEGRADED;
        }
        break;
      } else if (st_ == ST_SHUTDOWN && rule.reqRst) {
        if (rst) { latched_ = 0; ackRetries_ = 0; next = ST_FAILSAFE; }
        break;
      } else if (!rule.reqAck && !rule.reqRst) {
        next = rule.to;
        verifying_ = false;
        break;
      }
    }

    if (ack) {
      if (st_ == ST_FAILSAFE && maxSev == 2) {
        ackRetries_++;
        verifying_ = false;
        if (ackRetries_ >= MAX_ACK_RETRIES) {
          next = ST_SHUTDOWN;
          logEvent(now, EV_ACK, OUT_ACK_ESCALATED, st_, next, fidPre, chPre);
        } else {
          logEvent(now, EV_ACK, OUT_ACK_RETRY_FAIL, st_, st_, fidPre, chPre);
        }
      } else if (st_ == ST_FAILSAFE && maxSev < 2) {
        logEvent(now, EV_ACK, OUT_ACK_VERIFYING, st_, st_, fidPre, chPre);
      } else {
        logEvent(now, EV_ACK, OUT_ACK_IGNORED, st_, st_, fidPre, chPre);
      }
    }

    if (rst) {
      if (st_ == ST_SHUTDOWN && maxSev < 2) {
        logEvent(now, EV_RESET, OUT_RST_CLEARED, st_, next, fidPre, chPre);
      } else if (st_ == ST_SHUTDOWN && maxSev >= 2) {
        logEvent(now, EV_RESET, OUT_RST_BLOCKED, st_, st_, fidPre, chPre);
      } else {
        logEvent(now, EV_RESET, OUT_RST_IGNORED, st_, st_, fidPre, chPre);
      }
    }

    if (st_ == ST_NORMAL) ackRetries_ = 0;
    if (next != st_) {
      clrSet_ = false;
      logEvent(now, EV_STATE, OUT_NONE, st_, next, fidPre, chPre);
      st_ = next;
      transitions_++;
    }
  }

  bool popOneLog(TransitionLog& out, uint8_t& remaining) {
    if (logTail_ == logHead_) { remaining = 0; return false; }
    out = logs_[logTail_];
    logTail_ = (logTail_ + 1) % LOG_CAP;
    remaining = (logHead_ + LOG_CAP - logTail_) % LOG_CAP;
    return true;
  }

private:
  SystemState st_ = ST_NORMAL;
  uint32_t active_ = 0, latched_ = 0, prevCond_ = 0;
  uint32_t faultCount_ = 0, transitions_ = 0, recoveryOkMs_ = 0;
  bool verifying_ = false, clrSet_ = false;
  uint32_t clrMs_ = 0;
  uint8_t ackRetries_ = 0, ch_[F_COUNT]{};
  TransitionLog logs_[LOG_CAP]{};
  uint8_t logHead_ = 0, logTail_ = 0;
  uint32_t fTimes_[16]{};
  uint8_t fTimeHead_ = 0, fHistIds_[8]{}, fHistHead_ = 0, fHistCount_ = 0;

  void logEvent(uint32_t ms, FsmEvent ev, FsmOutcome out, uint8_t f, uint8_t t, uint8_t fid, uint8_t ch) {
    logs_[logHead_] = {ms, ev, out, f, t, fid, ch};
    logHead_ = (logHead_ + 1) % LOG_CAP;
    if (logHead_ == logTail_) logTail_ = (logTail_ + 1) % LOG_CAP;
  }
};

// ===================== CORE-0 OFFLINE REPLAY QUEUE ==========================
class OfflineQueue {
public:
  bool push(const ReplaySample& e) {
    if (count_ >= QUEUE_CAP) {
      uint8_t victim = 0;
      for (uint8_t k = 0; k < count_; k++)
        if (!buf_[(tail_ + k) % QUEUE_CAP].crit) { victim = k; break; }
      for (uint8_t k = victim; k + 1 < count_; k++)
        buf_[(tail_ + k) % QUEUE_CAP] = buf_[(tail_ + k + 1) % QUEUE_CAP];
      head_ = (head_ + QUEUE_CAP - 1) % QUEUE_CAP;
      count_--;
      dropped_++;
    }
    buf_[head_] = e;
    head_ = (head_ + 1) % QUEUE_CAP;
    count_++;
    return true;
  }
  bool peek(ReplaySample& out) const {
    if (!count_) return false;
    out = buf_[tail_];
    return true;
  }
  bool pop() {
    if (!count_) return false;
    tail_ = (tail_ + 1) % QUEUE_CAP;
    count_--;
    return true;
  }
  uint8_t  depth() const { return count_; }
  uint32_t dropped() const { return dropped_; }

private:
  ReplaySample buf_[QUEUE_CAP]{};
  uint8_t head_ = 0, tail_ = 0, count_ = 0;
  uint32_t dropped_ = 0;
};

// ===================== STAGGERED V0-V20 BLYNK SCHEDULER (CORE 0 ONLY) =======
// Schedules ALL 20 outbound Virtual Pins (V0-V8, V10-V20); V9 is inbound button.
// Strictly 1 write (or setProperty) per slot: 80 ms burst/replay, 100 ms normal.
class BlynkScheduler {
public:
  static constexpr uint8_t  N_OUT = 20;
  static constexpr uint32_t MASK_ALL         = (1UL << N_OUT) - 1;
  static constexpr uint32_t MASK_CRITICAL    = (1UL << 8) | (1UL << 13) | (1UL << 14)
                                             | (1UL << 16) | (1UL << 17);
  static constexpr uint32_t MASK_REPLAY_META = (1UL << 13) | (1UL << 12); // V14, V13 first
  static constexpr uint32_t MASK_REPLAY      = MASK_REPLAY_META | 0x0001FUL
                                             | (1UL << 5) | (1UL << 6) | (1UL << 7)
                                             | (1UL << 8) | (1UL << 9) | (1UL << 10)
                                             | (1UL << 17) | (1UL << 18);

  void onConnected() {
    burstMask_ = MASK_ALL;
    init_ = false;
    replayActive_ = false;
    v8ColorPending_ = false;
    cColorState_ = 255;
    hbIdx_ = 0;
    lastHbMs_ = millis();
  }

  void notifyEdgeBurst() { burstMask_ = MASK_ALL; }
  bool isBursting() const { return burstMask_ != 0; }
  bool isReplaying() const { return replayActive_; }

  void tick(const BmsTelemetryPacket& live, OfflineQueue& oq,
            bool wifiUp, int rssi, uint32_t now) {
#if !ENABLE_BLYNK
    (void)live; (void)oq; (void)wifiUp; (void)rssi; (void)now;
    replayActive_ = false;
    return;
#else
    if (!Blynk.connected()) { replayActive_ = false; return; }

    // 1. Smooth rotating heartbeat: refresh 1 idle pin every 1.5 s (full 20-pin sync / 30 s)
    if (!replayActive_ && burstMask_ == 0 && (uint32_t)(now - lastHbMs_) >= HB_ROTATE_MS) {
      lastHbMs_ = now;
      cSentMask_ &= ~(1UL << hbIdx_);
      hbIdx_ = (hbIdx_ + 1) % N_OUT;
    }

    // 2. Stage next queued offline sample for metadata-first staggered replay
    if (!replayActive_ && oq.peek(replayBuf_)) {
      replayActive_ = true;
      replayMask_ = MASK_REPLAY;
    }

    // 3. Enforce strict spacing: 80 ms during burst/replay, 100 ms normal
    uint32_t interval = (replayActive_ || burstMask_ != 0) ? TX_BURST_MS : TX_NORMAL_MS;
    if ((uint32_t)(now - lastTxMs_) < interval) return;

    // 4. Dedicated slot for V8 color property (never 2 calls in one tick)
    if (v8ColorPending_) {
      Blynk.setProperty(V8, "color", pendingColor_);
      if (Blynk.connected()) {
        cColorState_ = pendingColorState_;
        v8ColorPending_ = false;
        lastTxMs_ = now;
      }
      return;
    }

    // 5. Offline replay path: send V14="REPLAY" and V13=queueDepth strictly FIRST
    if (replayActive_) {
      uint8_t idx = (replayMask_ & (1UL << 13)) ? 13 :
                    (replayMask_ & (1UL << 12)) ? 12 :
                    nextSetBit(replayMask_, replayIdx_);
      if (idx < N_OUT) {
        if (sendReplayPin(idx, replayBuf_, oq.depth(), wifiUp, now)) {
          replayMask_ &= ~(1UL << idx);
          replayIdx_ = (idx + 1) % N_OUT;
          lastTxMs_ = now;
        }
        if (replayMask_ == 0) {
          oq.pop();
          replayActive_ = false;
          // Refresh ALL 20 live pins once queue hits 0 so zero replayed values linger
          burstMask_ |= (oq.depth() == 0) ? MASK_ALL : MASK_CRITICAL;
        }
        return;
      }
      oq.pop();
      replayActive_ = false;
    }

    // 6. Live staggered scheduling: critical bits -> burst bits -> delta check
    uint8_t picked = 255;
    uint32_t critPending = burstMask_ & MASK_CRITICAL;
    if (critPending) {
      picked = nextSetBit(critPending, liveIdx_);
    } else if (burstMask_) {
      picked = nextSetBit(burstMask_, liveIdx_);
    } else {
      for (uint8_t step = 0; step < N_OUT; step++) {
        uint8_t cand = (liveIdx_ + step) % N_OUT;
        if (needsSendLive(cand, live, oq.depth(), wifiUp, rssi, now)) {
          picked = cand;
          break;
        }
      }
    }

    if (picked < N_OUT) {
      if (sendLivePin(picked, live, oq.depth(), wifiUp, rssi, now)) {
        burstMask_ &= ~(1UL << picked);
        liveIdx_ = (picked + 1) % N_OUT;
        lastTxMs_ = now;
        if (burstMask_ == 0) init_ = true;
      }
    }
#endif
  }

private:
#if ENABLE_BLYNK
  static const uint8_t OUT_PINS[N_OUT];

  float    cV_[4]{}, cCur_ = 0, cTmax_ = 0, cSoc_ = 0, cSoh_ = 0, cImb_ = 0;
  uint8_t  cState_ = 255, cColorState_ = 255, cRelay_ = 255, cWeak_ = 255, cStrong_ = 255;
  uint8_t  cRisk_ = 255, cQ_ = 255, cMode_ = 255, cMlClass_ = 255, cMlConf_ = 255;
  int      cRssi_ = -999;
  char     cSum_[112] = "", cHist_[64] = "", cDer_[32] = "", cWifiH_[32] = "";
  uint32_t cSentMask_ = 0, lastSumTxMs_ = 0;
#else
  uint8_t  cColorState_ = 255;
#endif
  uint32_t burstMask_ = 0, replayMask_ = 0, lastTxMs_ = 0, lastHbMs_ = 0;
  uint8_t  liveIdx_ = 0, replayIdx_ = 0, hbIdx_ = 0, pendingColorState_ = 255;
  bool     init_ = false, replayActive_ = false, v8ColorPending_ = false;
  const char* pendingColor_ = "#00E676";
  ReplaySample replayBuf_{};

  static uint8_t nextSetBit(uint32_t mask, uint8_t start) {
    for (uint8_t s = 0; s < N_OUT; s++) {
      uint8_t idx = (start + s) % N_OUT;
      if (mask & (1UL << idx)) return idx;
    }
    return 255;
  }

#if ENABLE_BLYNK
  uint8_t currentModeCode() const {
    if (replayActive_) return 2;
    if (burstMask_ != 0) return 1;
    return 0;
  }

  static const char* modeText(uint8_t code) {
    return code == 2 ? "REPLAY" : code == 1 ? "BURST" : "LIVE";
  }

  static void formatWifi(char* out, size_t len, bool wifiUp, int rssi) {
    if (!wifiUp || rssi <= -100) strlcpy(out, "WiFi NONE", len);
    else snprintf(out, len, "WiFi %s %ddBm", rssiClass(rssi, true), rssi);
  }

  bool needsSendLive(uint8_t idx, const BmsTelemetryPacket& p, uint8_t qd,
                     bool wifiUp, int rssi, uint32_t now) const {
    if (!init_ || !(cSentMask_ & (1UL << idx))) return true;
    int effRssi = wifiUp ? rssi : -100;
    switch (idx) {
      case 0: case 1: case 2: case 3:
        return (idx < NUM_CELLS) && fabsf(p.v[idx] - cV_[idx]) > 0.010f;
      case 4:  return fabsf(p.currentA - cCur_) > 0.5f;
      case 5:  return fabsf(p.tMax - cTmax_) > 0.3f;
      case 6:  return fabsf(p.soc - cSoc_) > 0.2f;
      case 7:  return fabsf(p.soh - cSoh_) > 0.5f;
      case 8:  return p.sysState != cState_ || p.sysState != cColorState_ ||
                      p.rlyState != cRelay_ || p.weakIdx != cWeak_ || p.strongIdx != cStrong_;
      case 9:  return abs((int)p.risk - (int)cRisk_) >= 2;
      case 10: return fabsf(p.imbMv - cImb_) > 2.0f;
      case 11: return abs(effRssi - cRssi_) > 3;
      case 12: return qd != cQ_;
      case 13: return currentModeCode() != cMode_;
      case 14: return (strcmp(p.summary, cSum_) != 0) && ((uint32_t)(now - lastSumTxMs_) >= 5000);
      case 15: {
        char wh[32];
        formatWifi(wh, sizeof(wh), wifiUp, effRssi);
        return strcmp(wh, cWifiH_) != 0;
      }
      case 16: return strcmp(p.faultHist, cHist_) != 0;
      case 17: return p.mlClass != cMlClass_;
      case 18: return abs((int)p.mlConf - (int)cMlConf_) >= 5;
      case 19: return strcmp(p.derating, cDer_) != 0;
    }
    return false;
  }

  bool sendLivePin(uint8_t idx, const BmsTelemetryPacket& p, uint8_t qd,
                   bool wifiUp, int rssi, uint32_t now) {
    uint8_t pin = OUT_PINS[idx];
    int effRssi = wifiUp ? rssi : -100;
    char tmp[32];

    switch (idx) {
      case 0: case 1: case 2: case 3:
        Blynk.virtualWrite(pin, idx < NUM_CELLS ? p.v[idx] : 0.0f);
        break;
      case 4:  Blynk.virtualWrite(pin, p.currentA); break;
      case 5:  Blynk.virtualWrite(pin, p.tMax); break;
      case 6:  Blynk.virtualWrite(pin, p.soc); break;
      case 7:  Blynk.virtualWrite(pin, p.soh); break;
      case 8:
        snprintf(tmp, sizeof(tmp), "%s|%s|W%uS%u", stateName(p.sysState),
                 relayName(p.rlyState), (unsigned)(p.weakIdx + 1), (unsigned)(p.strongIdx + 1));
        Blynk.virtualWrite(pin, tmp);
        pendingColor_ = stateColor(p.sysState);
        pendingColorState_ = p.sysState;
        v8ColorPending_ = true;
        break;
      case 9:  Blynk.virtualWrite(pin, (int)p.risk); break;
      case 10: Blynk.virtualWrite(pin, p.imbMv); break;
      case 11: Blynk.virtualWrite(pin, effRssi); break;
      case 12: Blynk.virtualWrite(pin, (int)qd); break;
      case 13: Blynk.virtualWrite(pin, modeText(currentModeCode())); break;
      case 14: Blynk.virtualWrite(pin, p.summary); break;
      case 15:
        formatWifi(tmp, sizeof(tmp), wifiUp, effRssi);
        Blynk.virtualWrite(pin, tmp);
        break;
      case 16: Blynk.virtualWrite(pin, p.faultHist); break;
      case 17: Blynk.virtualWrite(pin, (int)p.mlClass); break;
      case 18: Blynk.virtualWrite(pin, (int)p.mlConf); break;
      case 19: Blynk.virtualWrite(pin, p.derating); break;
    }

    if (!Blynk.connected()) return false;
    cSentMask_ |= (1UL << idx);
    switch (idx) {
      case 0: case 1: case 2: case 3: if (idx < NUM_CELLS) cV_[idx] = p.v[idx]; break;
      case 4:  cCur_ = p.currentA; break;
      case 5:  cTmax_ = p.tMax; break;
      case 6:  cSoc_ = p.soc; break;
      case 7:  cSoh_ = p.soh; break;
      case 8:  cState_ = p.sysState; cRelay_ = p.rlyState; cWeak_ = p.weakIdx; cStrong_ = p.strongIdx; break;
      case 9:  cRisk_ = p.risk; break;
      case 10: cImb_ = p.imbMv; break;
      case 11: cRssi_ = effRssi; break;
      case 12: cQ_ = qd; break;
      case 13: cMode_ = currentModeCode(); break;
      case 14: strlcpy(cSum_, p.summary, sizeof(cSum_)); lastSumTxMs_ = now; break;
      case 15: formatWifi(cWifiH_, sizeof(cWifiH_), wifiUp, effRssi); break;
      case 16: strlcpy(cHist_, p.faultHist, sizeof(cHist_)); break;
      case 17: cMlClass_ = p.mlClass; break;
      case 18: cMlConf_ = p.mlConf; break;
      case 19: strlcpy(cDer_, p.derating, sizeof(cDer_)); break;
    }
    return true;
  }

  bool sendReplayPin(uint8_t idx, const ReplaySample& r, uint8_t qd, bool wifiUp, uint32_t now) {
    (void)wifiUp; (void)now;
    uint8_t pin = OUT_PINS[idx];
    char tmp[32];
    switch (idx) {
      case 0: case 1: case 2: case 3: Blynk.virtualWrite(pin, idx < NUM_CELLS ? r.v[idx] : 0.0f); break;
      case 4:  Blynk.virtualWrite(pin, r.cur); break;
      case 5:  Blynk.virtualWrite(pin, r.tMax); break;
      case 6:  Blynk.virtualWrite(pin, r.soc); break;
      case 7:  Blynk.virtualWrite(pin, r.soh); break;
      case 8:
        snprintf(tmp, sizeof(tmp), "%s|%s|W%uS%u", stateName(r.sysState),
                 relayName(r.rlyState), (unsigned)(r.weakIdx + 1), (unsigned)(r.strongIdx + 1));
        Blynk.virtualWrite(pin, tmp);
        pendingColor_ = stateColor(r.sysState);
        pendingColorState_ = r.sysState;
        v8ColorPending_ = true;
        break;
      case 9:  Blynk.virtualWrite(pin, (int)r.risk); break;
      case 10: Blynk.virtualWrite(pin, r.imbMv); break;
      case 12: Blynk.virtualWrite(pin, (int)qd); break;
      case 13: Blynk.virtualWrite(pin, "REPLAY"); break;
      case 17: Blynk.virtualWrite(pin, (int)r.mlClass); break;
      case 18: Blynk.virtualWrite(pin, (int)r.mlConf); break;
      default: return true;
    }
    if (!Blynk.connected()) return false;
    if (idx == 12) cQ_ = qd;
    if (idx == 13) cMode_ = 2;
    return true;
  }
#endif
};

#if ENABLE_BLYNK
const uint8_t BlynkScheduler::OUT_PINS[BlynkScheduler::N_OUT] = {
  V0, V1, V2, V3, V4, V5, V6, V7, V8,
  // V9 intentionally omitted — inbound ACK/RESET push button
  V10, V11, V12, V13, V14, V15, V16, V17, V18, V19, V20
};
#endif

// ===================== OLED ENGINE (CORE 1 uiTask ONLY) =====================
static const uint8_t WIFI_ON_BMP[] PROGMEM = {
  0x1F, 0x00, 0x60, 0xC0, 0x80, 0x20, 0x1F, 0x00, 0x20, 0x80,
  0x00, 0x00, 0x0E, 0x00, 0x04, 0x00, 0x04, 0x00
};
static const uint8_t WIFI_OFF_BMP[] PROGMEM = {
  0x80, 0x20, 0x4F, 0x00, 0x20, 0xC0, 0x10, 0x20, 0x08, 0x80,
  0x04, 0x00, 0x06, 0x00, 0x05, 0x00, 0x04, 0x80
};

class DisplayEngine {
public:
  bool begin() {
    oledOk_ = oled_.begin(SSD1306_SWITCHCAPVCC, 0x3C);
    if (!oledOk_) return false;
    oled_.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
    oled_.setTextSize(1);
    oled_.clearDisplay();
    oled_.display();
    memset(prevBuf_, 0, sizeof(prevBuf_));
    firstFlush_ = false;
    memset(prev_, 0, sizeof(prev_));
    lastPageMs_ = millis();
    forceRedraw_ = true;
    prevOverride_ = false;
    return true;
  }

  void nextPage(uint32_t now) {
    if (!oledOk_) return;
    page_ = (page_ + 1) % 4;
    lastPageMs_ = now;
    forceRedraw_ = true;
  }

  void render(const BmsTelemetryPacket& p, bool wifiUp, bool netOnline,
              bool replaying, bool bursting, int rssi, uint8_t qDepth, uint32_t now) {
    if (!oledOk_) return;

    // Reset auto-rotation timer cleanly when exiting fault override
    if (prevOverride_ && !p.faultOverride) {
      lastPageMs_ = now;
      forceRedraw_ = true;
    }
    prevOverride_ = p.faultOverride;

    if (!p.faultOverride && !forceRedraw_ && ((uint32_t)(now - lastPageMs_) >= PAGE_MS)) {
      lastPageMs_ = now;
      page_ = (page_ + 1) % 4;
    }

    char lines[6][22];
    memset(lines, 0, sizeof(lines));

    if (p.faultOverride) {
      bool blink = ((now / 400) & 1);
      snprintf(lines[0], 22, "%s CRITICAL FAULT", blink ? "!" : " ");
      snprintf(lines[1], 22, "STATE: %s", stateName(p.sysState));
      snprintf(lines[2], 22, "CODE : %s", FAULT_META[p.topFault].name);
      snprintf(lines[3], 22, "SRC  : %s CH%u", srcName(FAULT_META[p.topFault].src), (unsigned)p.topCh + 1);
      snprintf(lines[4], 22, "ML   : %-9s%3u%%", mlClassName(p.mlClass), (unsigned)p.mlConf);
      snprintf(lines[5], 22, "%s", p.sysState == ST_SHUTDOWN ? "HOLD RST 1s TO CLEAR" : "PRESS ACK TO RECOVER");
    } else if (page_ == 0) {
      snprintf(lines[0], 22, "STATUS  %-10s", stateName(p.sysState));
      snprintf(lines[1], 22, "SoC: %5.1f%% SoH:%3.0f%%", p.soc, p.soh);
      snprintf(lines[2], 22, "Pack:%5.2fV I:%5.1fA", p.vPack, p.currentA);
      snprintf(lines[3], 22, "Tmax:%4.1fC RLY:%-6s", p.tMax, relayName(p.rlyState));
      snprintf(lines[4], 22, "W:C%u %.2f S:C%u %.2f", p.weakIdx + 1, p.rawVMin, p.strongIdx + 1, p.rawVMax);
      snprintf(lines[5], 22, "Imb:%3.0fmV Thr:%3.0fmV", p.imbMv, p.thrWarnV * 1000.0f);
    } else if (page_ == 1) {
      snprintf(lines[0], 22, "CELLS (*=balance)");
      for (uint8_t i = 0; i < min((int)NUM_CELLS, 4); i++) {
        snprintf(lines[i + 1], 22, "C%u: %.3fV %s", i + 1, p.v[i], ((p.balMask >> i) & 1) ? "*" : " ");
      }
      snprintf(lines[5], 22, "Trend: %s %.1fmV/s",
               p.trend == TREND_RISING ? "UP" : p.trend == TREND_FALLING ? "DN" : "FLAT", p.imbSlopeMvS);
    } else if (page_ == 2) {
      snprintf(lines[0], 22, "THERMAL & LIMITS");
      snprintf(lines[1], 22, "T1:%4.1fC  T2:%4.1fC", p.t1, p.t2);
      snprintf(lines[2], 22, "dT/dt: %.2f C/s", p.dtdt);
      snprintf(lines[3], 22, "ISO  : %.0f ohm/V", p.isoOhmV);
      snprintf(lines[4], 22, "DCL  : %.0f A", p.dcl);
      snprintf(lines[5], 22, "CCL  : %.0f A", p.ccl);
    } else {
      snprintf(lines[0], 22, "TELEMETRY & ML");
      if (!wifiUp || rssi <= -100) {
        snprintf(lines[1], 22, "Cloud:%s NONE", netOnline ? "ON " : "OFF");
      } else {
        snprintf(lines[1], 22, "Cld:%s %s %ddBm", netOnline ? "ON " : "OFF",
                 rssiClass(rssi, true), rssi);
      }
      snprintf(lines[2], 22, "Mode:%-7s Q:%2u/%u",
               !netOnline ? "OFFLINE" : (replaying ? "REPLAY" : bursting ? "BURST" : "LIVE"),
               qDepth, QUEUE_CAP);
      snprintf(lines[3], 22, "ML:%-9s %3u%%", mlClassName(p.mlClass), (unsigned)p.mlConf);
      snprintf(lines[4], 22, "Faults: %lu", (unsigned long)p.faultCount);
      snprintf(lines[5], 22, "Uptime: %lus", (unsigned long)(now / 1000));
    }

    bool dirty = false;
    for (int i = 0; i < 6; i++) {
      if (forceRedraw_ || strcmp(lines[i], prev_[i]) != 0) {
        oled_.setCursor(0, i * 10 + 2);
        // Line 0 clears 19 chars (114 px) so Wi-Fi icon stays flicker-free
        oled_.print(i == 0 ? "                   " : "                     ");
        oled_.setCursor(0, i * 10 + 2);
        oled_.print(lines[i]);
        strncpy(prev_[i], lines[i], 21);
        prev_[i][21] = 0;
        dirty = true;
      }
    }

    if (forceRedraw_ || wifiUp != prevWifi_) {
      oled_.fillRect(114, 0, 12, 9, SSD1306_BLACK);
      oled_.drawBitmap(114, 0, wifiUp ? WIFI_ON_BMP : WIFI_OFF_BMP, 12, 9, SSD1306_WHITE);
      prevWifi_ = wifiUp;
      dirty = true;
    }

    forceRedraw_ = false;
    if (dirty) flushDirtyPages();
  }

private:
  void flushDirtyPages() {
    const uint8_t* buf = oled_.getBuffer();
    for (uint8_t pg = 0; pg < 8; pg++) {
      uint16_t base = (uint16_t)pg * 128;
      if (!firstFlush_ && memcmp(buf + base, prevBuf_ + base, 128) == 0) continue;
      Wire.beginTransmission(0x3C);
      Wire.write(0x00);
      Wire.write(0x21); Wire.write(0);  Wire.write(127);
      Wire.write(0x22); Wire.write(pg); Wire.write(pg);
      Wire.endTransmission();
      for (uint8_t off = 0; off < 128; off += 32) { // Safe under ESP32 128B I2C buffer
        Wire.beginTransmission(0x3C);
        Wire.write(0x40);
        Wire.write(buf + base + off, 32);
        Wire.endTransmission();
      }
      memcpy(prevBuf_ + base, buf + base, 128);
    }
    firstFlush_ = false;
  }

  Adafruit_SSD1306 oled_{128, 64, &Wire, -1, 400000UL, 400000UL};
  char prev_[6][22]{};
  uint8_t page_ = 0;
  uint8_t prevBuf_[1024]{};
  uint32_t lastPageMs_ = 0;
  bool oledOk_ = false, forceRedraw_ = false, prevWifi_ = false, prevOverride_ = false, firstFlush_ = true;
};

// ===================== GLOBAL HANDLES & SINGLE-WRITER SIGNALS ===============
static QueueHandle_t g_pktQueue     = nullptr; // 1-slot xQueueOverwrite mailbox (Core 1 -> Core 0)
static QueueHandle_t g_uiQueue      = nullptr; // 1-slot xQueueOverwrite mailbox (Core 1 -> uiTask)
static QueueHandle_t g_cmdQueue     = nullptr; // 4-slot command queue (Core 0 -> Core 1)
static TaskHandle_t  g_uiTaskHandle = nullptr; // Instant wake on button/relay/state/fault change

// Core-1-owned engines & debouncers
static BmsEngine          bms;
static SensorGuard        cellGuard, curGuard;
static RelayController    relay;
static FaultFsm           fsm;
static TinyMlGatekeeper   tinyMl;
static TelemetrySmoother  smoother;
static DebouncedInput     dbNext, dbRst, dbWeld, dbCan, dbRlyFb;

// uiTask-owned OLED state (Core 1, Priority 1)
static DisplayEngine      display;
static BmsTelemetryPacket g_uiPkt{};

// Core-0-owned engines
static OfflineQueue       oq;
static BlynkScheduler     scheduler;
static BmsTelemetryPacket g_core0Pkt{};

// Lock-free single-writer scalar flags & monotonic sequence counters
static volatile bool     g_simOutage      = false; // Written by Core 1 CLI (if SIM_INJECT), read by Core 0
static volatile bool     g_netOnline      = false; // Written by Core 0, read by Core 1
static volatile uint8_t  g_netMode        = 0;     // 0=OFFLINE, 1=LIVE, 2=BURST, 3=REPLAY
static volatile bool     g_wifiUp         = false; // Written by Core 0, read by Core 1
static volatile int      g_rssi           = -100;  // Written by Core 0, read by Core 1
static volatile uint32_t g_lastOnlineMs   = 0;     // Written by Core 0, read by Core 1
static volatile uint8_t  g_qDepthObs      = 0;     // Written by Core 0, read by Core 1
static volatile uint32_t g_qDropObs       = 0;     // Written by Core 0, read by Core 1
static volatile uint32_t g_dropSeq        = 0;     // Written by Core 0, read by Core 1
static volatile uint8_t  g_dropSrc        = 0;     // 1=WIFI, 2=BLYNK (written before g_dropSeq)
static volatile uint8_t  g_wifiDiscReason = 0;     // Written by Wi-Fi event handler
static volatile uint32_t g_pageReqSeq     = 0;     // Written by Core 1, read by uiTask

// Core-1 fault injection & diagnostics
#if SIM_INJECT
struct Inject { bool freeze, jump, spike, openWire, stuckOpen, weld, storm, tSens; float frozenV; } inj;
static float    lastRawV[NUM_CELLS]{};
#endif
static uint32_t g_maxGapMs = 0;

// ===================== HELPERS ==============================================
static float computeRisk(const BmsInfo& b, const FaultFsm& f, uint32_t now, bool subZeroCharge) {
  float r = 0.0f;
  r += constrain((b.imbalanceV * 1000.0f) * 0.5f, 0.0f, 35.0f);
  r += constrain(f.recentFaults(now, RISK_WIN_MS) * 6.0f, 0.0f, 35.0f);
  r += (b.soc < 20.0f) ? (20.0f - b.soc) : 0.0f;
  r += (b.tMax > 40.0f) ? (b.tMax - 40.0f) : 0.0f;
  r += subZeroCharge ? 25.0f : 0.0f;
  return constrain(r, 0.0f, 100.0f);
}

static bool debounce(uint8_t id, bool cond, uint32_t ms, uint32_t dtMs) {
  static uint32_t cnt[F_COUNT]{};
  cnt[id] = cond ? min((uint32_t)(cnt[id] + dtMs), ms) : 0;
  return cnt[id] >= ms;
}

static bool hyst(uint8_t id, float x, float trip, float rel, bool above,
                 uint32_t aMs, uint32_t rMs, uint32_t dtMs) {
  static bool st[F_COUNT]{};
  static uint32_t cnt[F_COUNT]{};
  bool chg = st[id] ? (above ? x < rel : x > rel) : (above ? x > trip : x < trip);
  uint32_t lim = st[id] ? rMs : aMs;
  if (chg) {
    cnt[id] = min((uint32_t)(cnt[id] + dtMs), lim);
    if (cnt[id] >= lim) { st[id] = !st[id]; cnt[id] = 0; }
  } else {
    cnt[id] = 0;
  }
  return st[id];
}

static float ntcC(int raw) {
  raw = constrain(raw, 1, 4094);
  return 1.0f / (logf(1.0f / (4095.0f / raw - 1.0f)) / 3950.0f + 1.0f / 298.15f) - 273.15f;
}

static int readAvg(uint8_t pin) {
  long s = 0;
  for (int k = 0; k < 4; k++) s += analogRead(pin);
  return (int)(s / 4);
}

static const char* fsmEventName(FsmEvent ev) {
  return (ev == EV_RELAY)     ? "RELAY" :
         (ev == EV_FAULT_SET) ? "FAULT_SET" :
         (ev == EV_FAULT_CLR) ? "FAULT_CLR" :
         (ev == EV_ACK)       ? "ACK" :
         (ev == EV_RESET)     ? "RESET" : "STATE";
}

#if ENABLE_BLYNK
// Core 0 callback — defers ACK vs RESET selection to authoritative Core 1 FSM
BLYNK_WRITE(V9) {
  if (param.asInt()) {
    uint8_t cmd = CMD_REMOTE_BTN;
    xQueueSend(g_cmdQueue, &cmd, 0);
  }
}
#endif

// ===================== CORE 0 TASK: BLYNK + WIFI + REPLAY ===================
void blynkTask(void*) {
  uint32_t lastTry = 0, lastQueueSampleMs = 0, seenBurstSeq = 0;
  uint8_t  prevState = 255, prevRelay = 255, prevMl = 255;
  uint32_t prevMask = 0;
  float    prevSoc = 0, prevCur = 0, prevT = 0;
  bool     blynkImmediate = false, hasPkt = false, wasOnline = false, qStarted = false;

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(false);
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
    g_wifiDiscReason = info.wifi_sta_disconnected.reason;
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.begin("Wokwi-GUEST", "", 6);
  lastTry = millis();
  NetState netSt = NET_WIFI_WAIT;

#if ENABLE_BLYNK
  Blynk.config(BLYNK_AUTH_TOKEN, BLYNK_SERVER, BLYNK_PORT);
#endif

  for (;;) {
    uint32_t now = millis();

    // 1. Drain latest lock-free snapshot from Core 1 mailbox (non-blocking)
    BmsTelemetryPacket fresh;
    if (xQueueReceive(g_pktQueue, &fresh, 0) == pdTRUE) {
      g_core0Pkt = fresh;
      hasPkt = true;
      if (fresh.burstSeq != seenBurstSeq) {
        seenBurstSeq = fresh.burstSeq;
        scheduler.notifyEdgeBurst();
      }
    }

    // 2. Non-blocking Wi-Fi + Blynk reconnect FSM
    bool rawWifiUp = (WiFi.status() == WL_CONNECTED);
    bool wifiUp = (!g_simOutage && rawWifiUp);
    g_wifiUp = wifiUp;

    if (g_simOutage) {
#if ENABLE_BLYNK
      if (netSt != NET_OUTAGE && Blynk.connected()) Blynk.disconnect();
#endif
      netSt = NET_OUTAGE;
      g_netOnline = false;
      g_rssi = -100;
    } else {
      switch (netSt) {
        case NET_OUTAGE:
          if (rawWifiUp) { netSt = NET_BLYNK_CONNECTING; blynkImmediate = true; }
          else           { netSt = NET_WIFI_CONNECTING; }
          g_netOnline = false; g_rssi = -100;
          break;
        case NET_WIFI_CONNECTING:
          if (rawWifiUp) {
            netSt = NET_BLYNK_CONNECTING; blynkImmediate = true;
          } else {
            WiFi.disconnect(false, false);
            WiFi.begin("Wokwi-GUEST", "", 6);
            lastTry = now;
            netSt = NET_WIFI_WAIT;
          }
          g_netOnline = false; g_rssi = -100;
          break;
        case NET_WIFI_WAIT:
          if (rawWifiUp) { netSt = NET_BLYNK_CONNECTING; blynkImmediate = true; }
          else if ((uint32_t)(now - lastTry) >= 10000) netSt = NET_WIFI_CONNECTING;
          g_netOnline = false; g_rssi = -100;
          break;
        case NET_BLYNK_CONNECTING:
          if (!rawWifiUp) { netSt = NET_WIFI_CONNECTING; g_netOnline = false; break; }
          {
            int rawRssi = WiFi.RSSI();
            g_rssi = (rawRssi >= -100 && rawRssi <= -10) ? rawRssi : -45; // guard Wokwi artifact
          }
#if ENABLE_BLYNK
          Blynk.run();
          if (Blynk.connected()) {
            netSt = NET_ONLINE;
            g_netOnline = true;
          } else if (blynkImmediate || ((uint32_t)(now - lastTry) >= 5000)) {
            blynkImmediate = false;
            lastTry = now;
            if (Blynk.connect(BLYNK_CONNECT_TO_MS)) {
              netSt = NET_ONLINE;
              g_netOnline = true;
            }
          }
#else
          netSt = NET_ONLINE;
          g_netOnline = true;
#endif
          break;
        case NET_ONLINE:
          if (!rawWifiUp) {
            g_dropSrc = 1; // WIFI drop
            g_dropSeq++;
            netSt = NET_WIFI_CONNECTING;
            g_netOnline = false;
            break;
          }
          {
            int rawRssi = WiFi.RSSI();
            g_rssi = (rawRssi >= -100 && rawRssi <= -10) ? rawRssi : -45; // guard Wokwi artifact
          }
#if ENABLE_BLYNK
          Blynk.run();
          if (!Blynk.connected()) {
            g_dropSrc = 2; // BLYNK drop
            g_dropSeq++;
            netSt = NET_BLYNK_CONNECTING;
            g_netOnline = false;
            lastTry = now;
            blynkImmediate = false;
          }
#endif
          break;
      }
    }

    if (g_netOnline) {
      g_lastOnlineMs = now;
      if (!wasOnline) {
        wasOnline = true;
        scheduler.onConnected();
      }
    } else {
      wasOnline = false;
    }

    // 3. Buffer meaningful offline events into Core-0 OfflineQueue
    if (hasPkt && !g_netOnline && (!qStarted || (uint32_t)(now - lastQueueSampleMs) >= 1000)) {
      const BmsTelemetryPacket& p = g_core0Pkt;
      bool eventChg = !qStarted || (p.sysState != prevState) || (p.rlyState != prevRelay)
                   || (p.activeMask != prevMask) || (p.mlClass != prevMl);
      bool deltaChg = (fabsf(p.soc - prevSoc) > 1.0f) || (fabsf(p.currentA - prevCur) > 2.0f)
                   || (fabsf(p.tMax - prevT) > 1.0f) || ((uint32_t)(now - lastQueueSampleMs) >= 10000);
      if (eventChg || deltaChg) {
        qStarted = true;
        lastQueueSampleMs = now;
        prevState = p.sysState; prevRelay = p.rlyState;
        prevMask = p.activeMask; prevMl = p.mlClass;
        prevSoc = p.soc; prevCur = p.currentA; prevT = p.tMax;
        ReplaySample rs{};
        rs.ms = p.ms;
        for (uint8_t i = 0; i < NUM_CELLS; i++) rs.v[i] = p.v[i];
        rs.cur = p.currentA; rs.tMax = p.tMax; rs.soc = p.soc; rs.soh = p.soh;
        rs.imbMv = p.imbMv; rs.sysState = p.sysState; rs.rlyState = p.rlyState;
        rs.weakIdx = p.weakIdx; rs.strongIdx = p.strongIdx; rs.risk = p.risk;
        rs.mlClass = p.mlClass; rs.mlConf = p.mlConf;
        rs.crit = eventChg ? 1 : 0;
        rs.rssi = g_rssi;
        oq.push(rs);
      }
    }

    // 4. Staggered 1-pin / 80-100ms delta-filtered Blynk scheduler
    if (hasPkt && g_netOnline) {
      scheduler.tick(g_core0Pkt, oq, wifiUp, g_rssi, now);
    }

    g_qDepthObs = oq.depth();
    g_qDropObs  = oq.dropped();
    g_netMode   = !g_netOnline ? 0 :
                  scheduler.isReplaying() ? 3 :
                  scheduler.isBursting()  ? 2 : 1;

    vTaskDelay(pdMS_TO_TICKS(10)); // Cleanly yields to WDT & Core 0 idle task
  }
}

// ===================== CORE 1 TASK: INSTANT OLED UI (Priority 1) ============
void uiTask(void*) {
  uint32_t lastUi = 0, seenPageSeq = 0;
  uint8_t  lastRly = 255, lastSt = 255, lastTopFault = 255;
  bool     hasPkt = false, firstUi = true;

  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(DISPLAY_MS));
    uint32_t now = millis();

    BmsTelemetryPacket fresh;
    if (xQueueReceive(g_uiQueue, &fresh, 0) == pdTRUE) {
      g_uiPkt = fresh;
      hasPkt = true;
    }
    if (!hasPkt) continue;

    uint32_t curPageSeq = g_pageReqSeq;
    bool nextPg = (curPageSeq != seenPageSeq);
    bool urgent = nextPg || (g_uiPkt.rlyState != lastRly)
               || (g_uiPkt.sysState != lastSt) || (g_uiPkt.topFault != lastTopFault);

    if (firstUi || urgent || (uint32_t)(now - lastUi) >= DISPLAY_MS) {
      firstUi      = false;
      lastUi       = now;
      lastRly      = g_uiPkt.rlyState;
      lastSt       = g_uiPkt.sysState;
      lastTopFault = g_uiPkt.topFault;
      if (nextPg) {
        seenPageSeq = curPageSeq;
        display.nextPage(now);
      }
      uint8_t nm = g_netMode;
      display.render(g_uiPkt, g_wifiUp, nm != 0,
                     nm == 3, nm == 2,
                     g_rssi, g_qDepthObs, now);
    }
  }
}

// ===================== CORE 1 CLI + PORTABLE LEDC PWM =======================
static void handleCmd(char c, bool& cliAck, bool& cliRst, const MlResult& ml) {
  switch (c) {
#if SIM_INJECT
    case 'f': inj.freeze = !inj.freeze; if (inj.freeze) inj.frozenV = lastRawV[NUM_CELLS > 1 ? 1 : 0]; break;
    case 'j': inj.jump = !inj.jump; break;
    case 's': inj.spike = true; break;
    case 'o': inj.openWire = !inj.openWire; break;
    case 'k': inj.stuckOpen = !inj.stuckOpen; break;
    case 'd': inj.weld = !inj.weld; break;
    case 'n': g_simOutage = !g_simOutage; break;
    case 'z': inj.storm = !inj.storm; break;
    case 't': inj.tSens = !inj.tSens; break;
    case 'x': memset(&inj, 0, sizeof(inj)); g_simOutage = false; break;
#endif
    case 'c': cliAck = true; break;
    case 'r': cliRst = true; break;
    case 'p':
      Serial.printf("{\"ev\":\"STATUS\",\"state\":\"%s\",\"relay\":\"%s\",\"ml\":\"%s\",\"conf\":%u,\"q\":%u,\"faults\":%lu,\"noise_rej\":%lu,\"dropped\":%lu,\"ack_retries\":%u,\"max_gap_ms\":%lu}\n",
        stateName(fsm.state()), relayName(relay.state()),
        mlClassName(ml.classId), (unsigned)ml.confPct,
        (unsigned)g_qDepthObs, (unsigned long)fsm.faultCount(),
        (unsigned long)cellGuard.noiseRejected(), (unsigned long)g_qDropObs,
        (unsigned)fsm.ackRetries(), (unsigned long)g_maxGapMs);
      g_maxGapMs = 0;
      break;
    case 'h':
#if SIM_INJECT
      Serial.println("cmds: f=freeze j=jump s=spike o=open k=stuck d=weld n=netOutage z=storm t=tSens x=clear c=ACK r=RESET p=status");
#else
      Serial.println("cmds: c=ACK r=RESET p=status h=help");
#endif
      break;
  }
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  static void hwPwmInit() {
    ledcAttachChannel(FAN, 25000, 8, 0);
    ledcAttachChannel(BUZ, 2000,  8, 2);
  }
  static void hwFanDuty(uint8_t duty) { ledcWrite(FAN, duty); }
  static void hwBuzTone(uint16_t hz)  { ledcWriteTone(BUZ, hz); }
#else
  static const uint8_t LEDC_CH_FAN = 0;
  static const uint8_t LEDC_CH_BUZ = 2;
  static void hwPwmInit() {
    ledcSetup(LEDC_CH_FAN, 25000, 8); ledcAttachPin(FAN, LEDC_CH_FAN);
    ledcSetup(LEDC_CH_BUZ, 2000,  8); ledcAttachPin(BUZ, LEDC_CH_BUZ);
  }
  static void hwFanDuty(uint8_t duty) { ledcWrite(LEDC_CH_FAN, duty); }
  static void hwBuzTone(uint16_t hz)  { ledcWriteTone(LEDC_CH_BUZ, hz); }
#endif

// ===================== CORE 1 TASK: 100 Hz EDGE + TINYML ====================
void edgeTask(void*) {
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t lastCtlMs = 0, lastMlMs = 0, lastTextMs = 0, lastPubMs = 0, lastLogMs = 0;
  uint32_t lastAnomBurstMs = 0, lastRiskDecayMs = 0, burstSeq = 0, seq = 0, prevMask = 0;
  uint32_t seenDropSeq = 0, rstDownMs = 0;
  uint8_t  prevState = ST_NORMAL, prevRelay = RLY_OPEN, prevMlClass = ML_NOMINAL, prevTopFault = F_NONE;
  uint16_t curTone = 0;
  float    prevCleanI = 0.0f, riskShown = 0.0f;
  bool     rstHeld = false, fanOn = false, firstPub = true, riskInit = false;
  uint32_t fanStopAt = 0;

  MlResult ml{ML_NOMINAL, 100, 0};
  char summaryBuf[112] = "NORMAL|SoH100%|R0|ML:NOMINAL(100%)|Nominal";
  char histBuf[64]     = "NONE";
  char derBuf[32]      = "DCL:100|CCL:50|ISO:500";

  for (;;) {
    uint32_t now = millis();
    uint32_t elapsed = lastCtlMs ? (uint32_t)(now - lastCtlMs) : SAMPLE_MS;
    if (lastCtlMs && elapsed > g_maxGapMs) g_maxGapMs = elapsed;
    uint32_t dtMs = constrain(elapsed, (uint32_t)1, (uint32_t)100);
    lastCtlMs = now;

    // 1. Inputs: Serial CLI + remote V9 commands + debounced physical buttons
    bool reqAck = false, reqRst = false;
    while (Serial.available()) handleCmd((char)Serial.read(), reqAck, reqRst, ml);

    uint8_t cmd = CMD_NONE;
    while (xQueueReceive(g_cmdQueue, &cmd, 0) == pdTRUE) {
      if (cmd == CMD_ACK)        reqAck = true;
      else if (cmd == CMD_RESET) reqRst = true;
      else if (cmd == CMD_REMOTE_BTN) {
        if (fsm.state() == ST_SHUTDOWN) reqRst = true;
        else                            reqAck = true;
      }
    }

    dbNext.update(digitalRead(BTN_NEXT) == LOW, BTN_DEBOUNCE_MS, now);
    if (dbNext.rose) {
      g_pageReqSeq++;
      if (g_uiTaskHandle) xTaskNotifyGive(g_uiTaskHandle);
    }

    bool rstActive = dbRst.update(digitalRead(BTN_RST) == LOW, BTN_DEBOUNCE_MS, now);
    if (dbRst.rose) { rstDownMs = now; rstHeld = false; }
    if (rstActive && !rstHeld && (uint32_t)(now - rstDownMs) >= (RST_HOLD_MS - BTN_DEBOUNCE_MS)) {
      rstHeld = true;
      reqRst = true;
    }
    if (dbRst.fell && !rstHeld) reqAck = true;

    // 2. High-speed ADC sampling + optional fault injection
    float rawV[NUM_CELLS], cleanV[NUM_CELLS], rawI, cleanI;
    for (uint8_t i = 0; i < NUM_CELLS; i++) {
      rawV[i] = (i < N_HW_CELLS) ? (readAvg(CELL_PINS[i]) * 4.5f / 4095.0f) : rawV[0] - 0.001f * i;
#if SIM_ADC_DITHER
      rawV[i] += random(-3, 4) * 0.001f;
#endif
#if SIM_INJECT
      lastRawV[i] = rawV[i];
#endif
    }
#if SIM_INJECT
    if (inj.freeze && NUM_CELLS > 1) rawV[1] = inj.frozenV;
    if (inj.jump && NUM_CELLS > 2)   rawV[2] += 0.45f;
    if (inj.openWire)                rawV[NUM_CELLS - 1] = 0.0f;
    if (inj.spike)                 { rawV[0] += 0.50f; inj.spike = false; }
    if (inj.storm)                 { rawV[random(NUM_CELLS)] += (random(2) ? 0.5f : -0.5f); }
#endif

    rawI = readAvg(I_PIN) * 200.0f / 4095.0f - 100.0f;
    if (fabsf(rawI) < 0.5f) rawI = 0.0f;
    int r1 = analogRead(T1_PIN), r2 = analogRead(T2_PIN);
#if SIM_INJECT
    if (inj.tSens) r1 = 5;
#endif
    float t1 = ntcC(r1), t2 = ntcC(r2);
    bool t1Ok = (r1 >= 20 && r1 <= 4075 && isfinite(t1));
    bool t2Ok = (r2 >= 20 && r2 <= 4075 && isfinite(t2));
    bool tSensRawBad = (!t1Ok || !t2Ok);
    float iso = readAvg(ISO_PIN) * 1000.0f / 4095.0f;

    // 3. SensorGuard + pre-EKF voltage/temperature fault checks
    curGuard.update(&rawI, &cleanI, dtMs, false);
    bool loadStep = (fabsf(cleanI - prevCleanI) > 15.0f);
    prevCleanI = cleanI;
    cellGuard.update(rawV, cleanV, dtMs, loadStep);

    bool openW = false, cellRangeBad = false, voltSensFault = false;
    uint8_t openCh = 0;
    for (uint8_t i = 0; i < NUM_CELLS; i++) {
      if (rawV[i] < 0.5f || rawV[i] > 4.45f) {
        if (!openW) { openW = true; openCh = i; }
        cellRangeBad = true;
        voltSensFault = true;
      }
      uint8_t f = cellGuard.flags(i);
      if (f & SF_RANGE) { cellRangeBad = true; voltSensFault = true; }
      if (f & (SF_FROZEN | SF_JUMP)) voltSensFault = true;
    }

    const BmsInfo& b = bms.update(cleanV, cleanI, t1, t2, iso, now, dtMs,
                                  voltSensFault, tSensRawBad, t1Ok, t2Ok, cellRangeBad);

    // 4. Deterministic fault evaluation (real dtMs + masked sensor cascades)
    uint32_t cond = 0; uint8_t ch[F_COUNT]{};
    uint8_t sensAnomScore = 0;

    bool subZeroCharge = !tSensRawBad && (min(b.t1, b.t2) < 0.0f && b.currentA < -0.5f);

    if (!cellRangeBad) {
      if (hyst(F_OV_WARN, b.vMax, 4.15f, 4.10f, true, 100, 1000, dtMs)) { cond |= fbit(F_OV_WARN); ch[F_OV_WARN] = b.strongIdx; }
      if (hyst(F_UV_WARN, b.vMin, 3.0f, 3.1f, false, 100, 1000, dtMs))  { cond |= fbit(F_UV_WARN); ch[F_UV_WARN] = b.weakIdx; }
      if (hyst(F_OV_CRIT, b.vMax, 4.25f, 4.20f, true, 100, 1000, dtMs)) { cond |= fbit(F_OV_CRIT); ch[F_OV_CRIT] = b.strongIdx; }
      if (hyst(F_UV_CRIT, b.vMin, 2.8f, 2.9f, false, 100, 1000, dtMs))  { cond |= fbit(F_UV_CRIT); ch[F_UV_CRIT] = b.weakIdx; }
      if (hyst(F_IMBALANCE, b.imbalanceV, b.thrWarnV, b.thrWarnV * 0.8f, true, 2000, 1000, dtMs)) {
        cond |= fbit(F_IMBALANCE); ch[F_IMBALANCE] = b.weakIdx;
      }
    } else {
      // Feed safe mid-pack values so hysteresis timers clear cleanly without cascading
      hyst(F_OV_WARN, 3.6f, 4.15f, 4.10f, true, 100, 1000, dtMs);
      hyst(F_UV_WARN, 3.6f, 3.0f, 3.1f, false, 100, 1000, dtMs);
      hyst(F_OV_CRIT, 3.6f, 4.25f, 4.20f, true, 100, 1000, dtMs);
      hyst(F_UV_CRIT, 3.6f, 2.8f, 2.9f, false, 100, 1000, dtMs);
      hyst(F_IMBALANCE, 0.0f, b.thrWarnV, b.thrWarnV * 0.8f, true, 2000, 1000, dtMs);
    }

    if (hyst(F_OC_CRIT, fabsf(b.currentA), 95.0f, 90.0f, true, 30, 1000, dtMs)) cond |= fbit(F_OC_CRIT);

    if (!tSensRawBad) {
      if (hyst(F_OT_WARN, b.tMax, 50.0f, 47.0f, true, 1000, 1000, dtMs)) cond |= fbit(F_OT_WARN);
      if (debounce(F_OT_CRIT, b.tMax > 60.0f, 1000, dtMs)) cond |= fbit(F_OT_CRIT);
      if (debounce(F_DTDT,    b.dtdt > 2.0f, 1000, dtMs))  cond |= fbit(F_DTDT);
      if (debounce(F_UT_CHG,  subZeroCharge, 500, dtMs)) { cond |= fbit(F_UT_CHG); ch[F_UT_CHG] = (b.t1 <= b.t2) ? 0 : 1; }
    } else {
      hyst(F_OT_WARN, 25.0f, 50.0f, 47.0f, true, 1000, 1000, dtMs);
      debounce(F_OT_CRIT, false, 1000, dtMs);
      debounce(F_DTDT,    false, 1000, dtMs);
      debounce(F_UT_CHG,  false, 500,  dtMs);
    }

    if (debounce(F_OPEN_WIRE, openW, 100, dtMs)) { cond |= fbit(F_OPEN_WIRE); ch[F_OPEN_WIRE] = openCh; }
    if (debounce(F_TSENS,     tSensRawBad, 500, dtMs)) { cond |= fbit(F_TSENS); ch[F_TSENS] = !t1Ok ? 0 : 1; }
    if (debounce(F_ISO,       b.isoOhmV < 100.0f, 500, dtMs)) cond |= fbit(F_ISO);

    bool canLost = dbCan.update(digitalRead(SW_CAN) == LOW, CAN_DEBOUNCE_MS, now);
    if (canLost || (g_lastOnlineMs && !g_netOnline && ((uint32_t)(now - g_lastOnlineMs) > COMM_TO_MS)))
      cond |= fbit(F_COMM_LOST);

    for (uint8_t i = 0; i < NUM_CELLS; i++) {
      uint8_t f = cellGuard.flags(i);
      if (f & SF_FROZEN) { cond |= fbit(F_ADC_FROZEN); ch[F_ADC_FROZEN] = i; sensAnomScore = max(sensAnomScore, (uint8_t)100); }
      if (!cellRangeBad && (f & SF_JUMP)) { cond |= fbit(F_ADC_JUMP); ch[F_ADC_JUMP] = i; sensAnomScore = max(sensAnomScore, (uint8_t)80); }
      if (f & SF_RANGE)  { cond |= fbit(F_ADC_RANGE);  ch[F_ADC_RANGE]  = i; sensAnomScore = max(sensAnomScore, (uint8_t)110); }
    }
    if (openW)       sensAnomScore = max(sensAnomScore, (uint8_t)110);
    if (tSensRawBad) sensAnomScore = max(sensAnomScore, (uint8_t)110);

    uint8_t cf = curGuard.flags(0);
    if ((cf & SF_JUMP)  && !(cond & fbit(F_ADC_JUMP)))  { cond |= fbit(F_ADC_JUMP);  ch[F_ADC_JUMP]  = NUM_CELLS; sensAnomScore = max(sensAnomScore, (uint8_t)80); }
    if ((cf & SF_RANGE) && !(cond & fbit(F_ADC_RANGE))) { cond |= fbit(F_ADC_RANGE); ch[F_ADC_RANGE] = NUM_CELLS; sensAnomScore = max(sensAnomScore, (uint8_t)110); }

    bool weldSw = dbWeld.update(digitalRead(SW_WELD) == LOW, RLY_DEBOUNCE_MS, now);
#if RELAY_HW_FB
    bool auxClosed = dbRlyFb.update(digitalRead(RELAY_FB) == HIGH, RLY_DEBOUNCE_MS, now);
#else
    bool auxClosed = relay.coilMain();
#endif
#if SIM_INJECT
    bool fbClosed = inj.weld ? true : inj.stuckOpen ? false : weldSw ? true : auxClosed;
#else
    bool fbClosed = weldSw ? true : auxClosed;
#endif
    RelayState prevRlySt = relay.state();
    relay.update(fbClosed, b.vPack, now, dtMs);
    if (relay.state() != prevRlySt) fsm.logRelay(now, prevRlySt, relay.state());

    if (relay.weldFault())  cond |= fbit(F_RELAY_WELD);
    if (relay.stuckFault()) cond |= fbit(F_RELAY_STUCK);
    if (relay.state() == RLY_FAULT) cond |= fbit(F_PRECHARGE);

    fsm.update(now, cond, ch, reqAck, reqRst);
    relay.setWant(fsm.wantRelayClosed());

    // 5. Actuators
    digitalWrite(K_PRE,    relay.precharging());
    digitalWrite(K_MAIN,   relay.coilMain());
    digitalWrite(RELAY_IN, relay.coilMain() ? RELAY_ON_LVL : RELAY_OFF_LVL);

    SystemState st = fsm.state();
    digitalWrite(LED_G, st == ST_NORMAL);
    digitalWrite(LED_Y, st == ST_DEGRADED);
    digitalWrite(LED_R, st == ST_FAILSAFE || (st == ST_SHUTDOWN && ((now / 150) & 1)));
    bool beep = (st == ST_SHUTDOWN && (now % 400 < 200)) || (st == ST_FAILSAFE && (now % 1000 < 150));
    uint16_t wantTone = beep ? (st == ST_SHUTDOWN ? 2200 : 1200) : 0;
    if (wantTone != curTone) { curTone = wantTone; hwBuzTone(wantTone); }

    if (b.tMax > 35.0f) { fanOn = true; fanStopAt = now + 3000; }
    else if (b.tMax < 32.0f && (int32_t)(now - fanStopAt) >= 0) fanOn = false;
    hwFanDuty(fanOn ? (uint8_t)constrain(map((long)b.tMax, 35L, 55L, 100L, 255L), 100L, 255L) : 0);

    // 6. TinyML int8 Gatekeeper inference (~20 Hz, plus instant update on any transition)
    bool mlUrgent = (st != prevState) || (relay.state() != prevRelay) || (cond != prevMask);
    if (mlUrgent || (uint32_t)(now - lastMlMs) >= 50) {
      lastMlMs = now;
      bool critActive = (st == ST_FAILSAFE || st == ST_SHUTDOWN || openW || subZeroCharge ||
                         relay.weldFault() || relay.stuckFault() ||
                         (cond & (fbit(F_OV_CRIT) | fbit(F_UV_CRIT) | fbit(F_OC_CRIT) |
                                  fbit(F_OT_CRIT) | fbit(F_UT_CHG) | fbit(F_ISO))));
      ml = tinyMl.infer(b.imbalanceV * 1000.0f, b.tMax, b.dtdt,
                        b.vMin, b.vMax, b.currentA, sensAnomScore, critActive);
    }

    // Instant rise, smooth -5 pts/s decay on risk score
    float rawRisk = computeRisk(b, fsm, now, subZeroCharge);
    if (!riskInit || rawRisk >= riskShown) {
      riskShown = rawRisk;
      lastRiskDecayMs = now;
      riskInit = true;
    } else if ((uint32_t)(now - lastRiskDecayMs) >= 1000) {
      lastRiskDecayMs = now;
      riskShown = max(rawRisk, riskShown - 5.0f);
    }
    uint8_t risk = (uint8_t)lroundf(constrain(riskShown, 0.0f, 100.0f));
    uint8_t topF = fsm.topFault();

    // 7. Formatted text buffers (2 Hz + instant on state/relay/fault transitions)
    if (mlUrgent || (uint32_t)(now - lastTextMs) >= 500) {
      lastTextMs = now;
      char rec[48];
      if (st == ST_SHUTDOWN)              snprintf(rec, sizeof(rec), "Inspect weld; hold RST 1s");
      else if (st == ST_FAILSAFE)         snprintf(rec, sizeof(rec), "Isolate %s & ACK", FAULT_META[topF].name);
      else if (b.imbalanceV > b.thrWarnV) snprintf(rec, sizeof(rec), "Balance cell C%u", b.weakIdx + 1);
      else                                snprintf(rec, sizeof(rec), "Nominal");
      snprintf(summaryBuf, sizeof(summaryBuf), "%s|SoH%d%%|R%u|ML:%s(%u%%)|%s",
               stateName(st), (int)b.soh, (unsigned)risk,
               mlClassName(ml.classId), (unsigned)ml.confPct, rec);
      fsm.formatHistory(histBuf, sizeof(histBuf));
      snprintf(derBuf, sizeof(derBuf), "DCL:%d|CCL:%d|ISO:%d",
               (int)lroundf(b.dcl), (int)lroundf(b.ccl), (int)lroundf(b.isoOhmV));
    }

    // 8. Lock-free 1-slot snapshots to Core 0 (Blynk) & Core 1 (uiTask)
    bool uiUrgent = (st != prevState) || (relay.state() != prevRelay) || (topF != prevTopFault);
    bool stateOrAnomaly = (st != prevState) || (relay.state() != prevRelay)
                       || (cond != prevMask) || (ml.classId != prevMlClass);
    if (stateOrAnomaly || (ml.classId != ML_NOMINAL && ((uint32_t)(now - lastAnomBurstMs) >= 2000))) {
      lastAnomBurstMs = now;
      burstSeq++;
    }

    if (firstPub || stateOrAnomaly || uiUrgent || ((uint32_t)(now - lastPubMs) >= 100)) {
      bool wakeUi = firstPub || uiUrgent;
      firstPub = false;
      lastPubMs = now;
      prevState = st; prevRelay = relay.state(); prevTopFault = topF;
      prevMask = cond; prevMlClass = ml.classId;

      bool faultBypass = (cond != 0 || openW);
      BmsTelemetryPacket pkt{};
      pkt.ms = now;
      pkt.seq = ++seq;
      pkt.activeMask = cond;
      pkt.faultCount = fsm.faultCount();
      pkt.burstSeq = burstSeq;
      for (uint8_t i = 0; i < NUM_CELLS; i++)
        pkt.v[i] = smoother.update(i, b.v[i], 0.050f, faultBypass);
      pkt.rawVMin     = b.vMin;
      pkt.rawVMax     = b.vMax;
      pkt.vPack       = b.vPack;
      pkt.imbMv       = smoother.update(NUM_CELLS + 2, b.imbalanceV * 1000.0f, 15.0f, faultBypass);
      pkt.imbSlopeMvS = b.imbSlopeMvS;
      pkt.thrWarnV    = b.thrWarnV;
      pkt.currentA    = smoother.update(NUM_CELLS + 0, b.currentA, 5.0f, faultBypass);
      pkt.t1          = b.t1;
      pkt.t2          = b.t2;
      pkt.tMax        = smoother.update(NUM_CELLS + 1, b.tMax, 2.0f, faultBypass);
      pkt.dtdt        = b.dtdt;
      pkt.isoOhmV     = smoother.update(NUM_CELLS + 5, b.isoOhmV, 40.0f, faultBypass);
      pkt.soc         = smoother.update(NUM_CELLS + 3, b.soc, 2.0f, faultBypass);
      pkt.soh         = smoother.update(NUM_CELLS + 4, b.soh, 1.0f, faultBypass);
      pkt.dcl         = b.dcl;
      pkt.ccl         = b.ccl;
      pkt.balMask     = b.balMask;
      pkt.sysState    = st;
      pkt.rlyState    = relay.state();
      pkt.topFault    = topF;
      pkt.topCh       = fsm.topChannel();
      pkt.weakIdx     = b.weakIdx;
      pkt.strongIdx   = b.strongIdx;
      pkt.risk        = risk;
      pkt.trend       = b.trend;
      pkt.faultOverride = fsm.faultScreenActive() ? 1 : 0;
      pkt.ackRetries  = fsm.ackRetries();
      pkt.mlClass     = ml.classId;
      pkt.mlConf      = ml.confPct;
      pkt.mlScore     = ml.margin;
      strlcpy(pkt.summary, summaryBuf, sizeof(pkt.summary));
      strlcpy(pkt.faultHist, histBuf, sizeof(pkt.faultHist));
      strlcpy(pkt.derating, derBuf, sizeof(pkt.derating));

      xQueueOverwrite(g_pktQueue, &pkt);
      xQueueOverwrite(g_uiQueue, &pkt);
      if (wakeUi && g_uiTaskHandle) xTaskNotifyGive(g_uiTaskHandle);
    }

    // 9. Strictly 1 Hz Serial JSON log (burst-drains up to 2 extra events when ev_rem > 4)
    if ((uint32_t)(now - lastLogMs) >= LOG_PERIOD_MS) {
      lastLogMs = now;
      uint32_t curDropSeq = g_dropSeq;
      uint8_t dropEv = 0;
      if (curDropSeq != seenDropSeq) {
        seenDropSeq = curDropSeq;
        dropEv = g_dropSrc;
      }

      TransitionLog tl{};
      uint8_t remEv = 0;
      bool hasEv = fsm.popOneLog(tl, remEv);

      if (hasEv) {
        Serial.printf("{\"t\":%lu,\"state\":\"%s\",\"rly\":\"%s\",\"ml\":\"%s(%u%%)\",\"soc\":%.1f,\"imb_mV\":%.0f,\"I\":%.1f,\"tMin\":%.1f,\"tMax\":%.1f,\"ccl\":%.0f,\"dcl\":%.0f,\"rawT\":[%d,%d],\"risk\":%u,\"q\":%u,\"wifi\":%d,\"blynk\":%d,\"ev\":\"%s\",\"out\":\"%s\",\"fault\":\"%s\",\"ev_rem\":%u,\"drop\":\"%s\",\"reason\":%u}\n",
          (unsigned long)now, stateName(st), relayName(relay.state()),
          mlClassName(ml.classId), (unsigned)ml.confPct,
          b.soc, b.imbalanceV * 1000.0f,
          b.currentA, min(b.t1, b.t2), b.tMax, b.ccl, b.dcl, r1, r2,
          (unsigned)risk, (unsigned)g_qDepthObs,
          g_wifiUp ? 1 : 0, g_netOnline ? 1 : 0,
          fsmEventName(tl.ev), outcomeName(tl.out), FAULT_META[tl.faultId].name, (unsigned)remEv,
          dropEv == 1 ? "WIFI" : dropEv == 2 ? "BLYNK" : "NONE",
          dropEv == 1 ? (unsigned)g_wifiDiscReason : 0u);

        for (int extra = 0; extra < 2 && remEv > 4; extra++) {
          TransitionLog ex{};
          if (!fsm.popOneLog(ex, remEv)) break;
          Serial.printf("{\"t\":%lu,\"ev\":\"%s\",\"out\":\"%s\",\"fault\":\"%s\",\"ev_rem\":%u}\n",
            (unsigned long)now, fsmEventName(ex.ev), outcomeName(ex.out),
            FAULT_META[ex.faultId].name, (unsigned)remEv);
        }
      } else {
        Serial.printf("{\"t\":%lu,\"state\":\"%s\",\"rly\":\"%s\",\"ml\":\"%s(%u%%)\",\"soc\":%.1f,\"imb_mV\":%.0f,\"I\":%.1f,\"tMin\":%.1f,\"tMax\":%.1f,\"ccl\":%.0f,\"dcl\":%.0f,\"rawT\":[%d,%d],\"risk\":%u,\"q\":%u,\"rssi\":%d,\"wifi\":%d,\"blynk\":%d,\"drop\":\"%s\",\"reason\":%u}\n",
          (unsigned long)now, stateName(st), relayName(relay.state()),
          mlClassName(ml.classId), (unsigned)ml.confPct,
          b.soc, b.imbalanceV * 1000.0f,
          b.currentA, min(b.t1, b.t2), b.tMax, b.ccl, b.dcl, r1, r2,
          (unsigned)risk, (unsigned)g_qDepthObs,
          (int)g_rssi, g_wifiUp ? 1 : 0, g_netOnline ? 1 : 0,
          dropEv == 1 ? "WIFI" : dropEv == 2 ? "BLYNK" : "NONE",
          dropEv == 1 ? (unsigned)g_wifiDiscReason : 0u);
      }
    }

    // 10. Non-blocking deterministic 100 Hz sleep + watchdog yield
    TickType_t xNow = xTaskGetTickCount();
    if ((int32_t)(xNow - lastWake) >= (int32_t)pdMS_TO_TICKS(SAMPLE_MS)) {
      lastWake = xNow;
      vTaskDelay(pdMS_TO_TICKS(1));
    } else {
      vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SAMPLE_MS));
    }
  }
}

void setup() {
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  analogReadResolution(12);

  for (uint8_t p : {LED_G, LED_Y, LED_R, K_PRE, K_MAIN}) pinMode(p, OUTPUT);
  for (uint8_t p : {BTN_NEXT, BTN_RST, SW_WELD, SW_CAN}) pinMode(p, INPUT_PULLUP);
  hwPwmInit();
  hwFanDuty(0);
  hwBuzTone(0);

  pinMode(RELAY_IN, OUTPUT);
  digitalWrite(RELAY_IN, RELAY_OFF_LVL);
  pinMode(RELAY_FB, INPUT_PULLDOWN);

  uint32_t t0 = millis();
  dbNext.begin(digitalRead(BTN_NEXT) == LOW, t0);
  dbRst.begin(digitalRead(BTN_RST) == LOW, t0);
  dbWeld.begin(digitalRead(SW_WELD) == LOW, t0);
  dbCan.begin(digitalRead(SW_CAN) == LOW, t0);
  dbRlyFb.begin(digitalRead(RELAY_FB) == HIGH, t0);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  if (!display.begin()) {
    Serial.println("{\"ev\":\"WARN\",\"msg\":\"OLED not found; running headless\"}");
  }

  float initSum = 0.0f;
  uint8_t initCnt = 0;
  for (uint8_t i = 0; i < N_HW_CELLS; i++) {
    float v0 = readAvg(CELL_PINS[i]) * 4.5f / 4095.0f;
    if (v0 >= 0.5f && v0 <= 4.45f) { initSum += v0; initCnt++; }
  }
  float initV = initCnt ? (initSum / initCnt) : 3.7f;
  bms.begin(initV, t0);
  cellGuard.begin(NUM_CELLS, 0.2f, 4.48f, 0.35f, 0.002f, FROZEN_MS, true);
  curGuard.begin(1, -110.0f, 110.0f, 50.0f, 0.01f, FROZEN_MS, false);
  relay.begin(t0);
  fsm.begin();
  tinyMl.begin();

  g_pktQueue = xQueueCreate(1, sizeof(BmsTelemetryPacket));
  g_uiQueue  = xQueueCreate(1, sizeof(BmsTelemetryPacket));
  g_cmdQueue = xQueueCreate(4, sizeof(uint8_t));
  if (!g_pktQueue || !g_uiQueue || !g_cmdQueue) {
    Serial.println("{\"ev\":\"FATAL\",\"msg\":\"Queue alloc failed\"}");
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
  }

  BaseType_t okUi = xTaskCreatePinnedToCore(uiTask,    "oledUi",   4096, NULL, 1, &g_uiTaskHandle, 1);
  BaseType_t ok1  = xTaskCreatePinnedToCore(edgeTask,  "edgeML",   8192, NULL, 3, NULL, 1);
  BaseType_t ok0  = xTaskCreatePinnedToCore(blynkTask, "blynkNet", 8192, NULL, 1, NULL, 0);
  if (okUi != pdPASS || ok1 != pdPASS || ok0 != pdPASS) {
    Serial.println("{\"ev\":\"FATAL\",\"msg\":\"Task create failed\"}");
  }

  Serial.printf("{\"ev\":\"BOOT\",\"mcu\":\"ESP32-S3\",\"cells\":%u,\"arena_B\":%u}\n",
                (unsigned)NUM_CELLS, (unsigned)ML_ARENA_BYTES);
}

void loop() {
  vTaskDelete(NULL);
}
