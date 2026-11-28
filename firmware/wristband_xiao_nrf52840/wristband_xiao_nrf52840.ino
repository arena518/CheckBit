/*
 * =====================================================================================
 *  CheckBit Wristband Firmware  (PHASE 1)          target: Seeed XIAO nRF52840 Sense
 * =====================================================================================
 *
 *  BOARD PACKAGE (Arduino IDE -> Boards Manager):
 *    Additional Boards Manager URL:
 *      https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
 *    Install : "Seeed nRF52 Boards"            (NOT "Seeed nRF52 mbed-enabled Boards")
 *    Select  : Tools -> Board -> "Seeed XIAO nRF52840 Sense"
 *    Reason  : the non-mbed core ships Adafruit Bluefruit + FreeRTOS tickless idle,
 *              which gives System-ON sleep (~ a few uA) inside every delay()/block.
 *
 *  ARDUINO LIBRARY MANAGER - exact names:
 *    1. "SparkFun MAX3010x Pulse and Proximity Sensor Library"  (SparkFun Electronics)
 *    2. "Adafruit TMP117"                                     (Adafruit)
 *         -> also accept its dependencies: "Adafruit BusIO", "Adafruit Unified Sensor"
 *    3. "Seeed Arduino LSM6DS3"                               (Seeed Studio, >= 2.0.3)
 *    (Bluefruit / bluefruit.h is bundled with the board package - do not install.)
 *
 *  OPERATING CYCLE (every 30 s):
 *    sleep --> wake --> MAX30102 wear check (0.4 s)
 *          --> if worn: 4 s PPG window @25 Hz + accelerometer motion gating
 *          --> TMP117 one-shot (125 ms) --> battery ADC
 *          --> BLE non-connectable advertisement for 3 s --> sleep
 *
 *  FALL PATH (asynchronous, any time):
 *    LSM6DS3 hardware free-fall detector -> INT1 -> wakes MCU immediately
 *    -> 1 s high-rate impact search (>= 2.5 g) -> 2 s post-impact stillness check
 *    -> confirmed fall: immediate 10 s advertisement @20 ms interval,
 *       FLAG_FALL then repeated in the next 4 regular cycles (fall_event_id dedupes).
 * =====================================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <bluefruit.h>
#include <MAX30105.h>          // SparkFun lib: MAX30105 class also drives the MAX30102
#include <spo2_algorithm.h>    // Maxim reference HR/SpO2 algorithm (25 Hz, 100 samples)
#include <Adafruit_TMP117.h>
#include <LSM6DS3.h>
#include "checkbit_protocol.h"

// ------------------------------------------------------------------ build options
#define DEBUG_SERIAL     1     // 0 for field use (saves power / flash)
#define ENABLE_WATCHDOG  1     // auto-recovers from I2C lockups; double-tap RESET to enter bootloader

#if DEBUG_SERIAL
  #define LOG(...) Serial.printf(__VA_ARGS__)
#else
  #define LOG(...) do {} while (0)
#endif

#if !defined(PIN_LSM6DS3TR_C_INT1) || !defined(PIN_VBAT) || !defined(VBAT_ENABLE)
  #error "Select board 'Seeed XIAO nRF52840 Sense' from the non-mbed 'Seeed nRF52 Boards' package."
#endif

// ------------------------------------------------------------------ timing
static const uint32_t CYCLE_PERIOD_MS      = 30000;
static const uint16_t ADV_NORMAL_SECONDS   = 3;
static const uint16_t ADV_FALL_SECONDS     = 10;
static const uint16_t ADV_NORMAL_INTERVAL  = 160;   // x0.625 ms = 100 ms
static const uint16_t ADV_FALL_INTERVAL    = 32;    // x0.625 ms =  20 ms
static const int8_t   BLE_TX_POWER_DBM     = 4;     // nRF52840: -40..+8 dBm
static const uint8_t  FALL_REPEAT_CYCLES   = 4;     // FLAG_FALL also sent in next 4 cycles (~2 min)
static const uint32_t WATCHDOG_TIMEOUT_S   = 120;

// ------------------------------------------------------------------ MAX30102 / PPG
static const uint8_t  PPG_LED_BRIGHTNESS   = 0x3C;  // ~12 mA; raise if wrist signal is weak
static const uint8_t  PPG_SAMPLE_AVG       = 4;     // 100 Hz / 4 = 25 Hz effective (algorithm requires 25 Hz)
static const uint8_t  PPG_LED_MODE         = 2;     // Red + IR
static const int      PPG_SAMPLE_RATE      = 100;
static const int      PPG_PULSE_WIDTH      = 411;   // us, 18-bit
static const int      PPG_ADC_RANGE        = 4096;  // nA full scale
static const uint16_t PPG_BUFFER_LEN       = 100;   // 4 s @ 25 Hz - fixed by spo2_algorithm
static const uint16_t WEAR_CHECK_SAMPLES   = 10;    // ~0.4 s
static const uint16_t WEAR_SETTLE_SAMPLES  = 3;     // discard while LED/ADC settle
static const uint32_t WEAR_IR_THRESHOLD    = 30000; // IR DC counts; CALIBRATE on your wrist (see docs)
static const uint32_t PPG_POLL_MS          = 20;    // SparkFun lib keeps only 4 samples - poll faster than 160 ms
static const uint32_t PPG_WINDOW_TIMEOUT   = 6000;
static const float    PERFUSION_MIN        = 0.0005f; // IR AC/DC; below = no usable pulse
static const float    PERFUSION_MAX        = 0.10f;   // above = motion/slipping sensor
static const int32_t  HR_MIN = 35, HR_MAX = 200;
static const int32_t  SPO2_MIN = 70, SPO2_MAX = 100;

// ------------------------------------------------------------------ motion / activity (std-dev of |a| in g)
static const float MOTION_ARTIFACT_STD_G   = 0.08f; // PPG discarded above this
static const float ACT_LIGHT_STD_G         = 0.02f;
static const float ACT_MODERATE_STD_G      = 0.08f;
static const float ACT_VIGOROUS_STD_G      = 0.25f;

// ------------------------------------------------------------------ fall detection
static const uint8_t  FF_DURATION_SAMPLES  = 6;     // @52 Hz -> ~115 ms of free fall
static const uint8_t  FF_THRESHOLD_312MG   = 0x03;
static const float    IMPACT_THRESHOLD_G   = 2.5f;
static const uint32_t FALL_IMPACT_WINDOW_MS   = 1000;
static const uint32_t POST_IMPACT_SETTLE_MS   = 500;
static const uint32_t POST_IMPACT_OBSERVE_MS  = 2000;
static const float    POST_IMPACT_STILL_STD_G = 0.15f;

// ------------------------------------------------------------------ skin temperature
static const float SKIN_TEMP_MIN_C = 20.0f, SKIN_TEMP_MAX_C = 45.0f;

// ------------------------------------------------------------------ LSM6DS3TR-C registers
namespace imu_reg {
constexpr uint8_t CTRL1_XL    = 0x10;
constexpr uint8_t CTRL2_G     = 0x11;
constexpr uint8_t CTRL6_C     = 0x15;
constexpr uint8_t WAKE_UP_SRC = 0x1B;
constexpr uint8_t TAP_CFG     = 0x58;
constexpr uint8_t WAKE_UP_DUR = 0x5C;
constexpr uint8_t FREE_FALL   = 0x5D;
constexpr uint8_t MD1_CFG     = 0x5E;
}
static const uint8_t XL_52HZ_8G      = 0x3C;  // ODR 52 Hz,  FS +-8 g
static const uint8_t XL_416HZ_8G     = 0x6C;  // ODR 416 Hz, FS +-8 g
static const uint8_t CTRL6_XL_LOWPWR = 0x10;  // XL_HM_MODE=1 -> low-power/normal mode
static const uint8_t CTRL6_XL_HIPERF = 0x00;
static const uint8_t WU_SRC_FF_IA    = 0x20;

// ------------------------------------------------------------------ peripherals
MAX30105        ppg;
Adafruit_TMP117 tmp117;
LSM6DS3         imu(I2C_MODE, 0x6A);  // on-board IMU, internal I2C bus (handled by the library)

static bool g_ppgOk = false, g_tmpOk = false, g_imuOk = false;

static uint32_t g_irBuf[PPG_BUFFER_LEN];
static uint32_t g_redBuf[PPG_BUFFER_LEN];

// ------------------------------------------------------------------ state
struct State {
  bool    worn = false, hrValid = false, spo2Valid = false, tempValid = false, motionArtifact = false;
  uint8_t hr = 0, spo2 = 0, activity = cb::ACT_REST, battery = 0;
  int16_t tempCenti = cb::TEMP_INVALID;
};
static State    g_state;
static uint16_t g_seq = 0;
static uint8_t  g_fallEventId = 0;
static uint8_t  g_fallRepeatLeft = 0;
static uint32_t g_lastMovementMs = 0;
static uint32_t g_nextCycleMs = 0;

// median-of-3 history to suppress single-cycle outliers
static uint8_t g_hrHist[3], g_spo2Hist[3];
static uint8_t g_hrHistN = 0, g_spo2HistN = 0;

static SemaphoreHandle_t g_wakeSem;
static volatile bool     g_imuIrq = false;

// ===================================================================== helpers
struct RunningStats {             // Welford online mean / std-dev
  uint32_t n = 0;
  float mean = 0.0f, m2 = 0.0f;
  void add(float x) { n++; float d = x - mean; mean += d / n; m2 += d * (x - mean); }
  float stddev() const { return n > 1 ? sqrtf(m2 / (n - 1)) : 0.0f; }
};

static void feedWatchdog() {
#if ENABLE_WATCHDOG
  NRF_WDT->RR[0] = WDT_RR_RR_Reload;
#endif
}

static void startWatchdog() {
#if ENABLE_WATCHDOG
  NRF_WDT->CONFIG = (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) |
                    (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
  NRF_WDT->CRV    = WATCHDOG_TIMEOUT_S * 32768UL;
  NRF_WDT->RREN   = WDT_RREN_RR0_Msk;
  NRF_WDT->TASKS_START = 1;
#endif
}

static uint8_t pushMedian(uint8_t* hist, uint8_t& n, uint8_t value) {
  if (n < 3) { hist[n++] = value; } else { hist[0] = hist[1]; hist[1] = hist[2]; hist[2] = value; }
  if (n == 1) return hist[0];
  if (n == 2) return (uint8_t)((hist[0] + hist[1] + 1) / 2);
  uint8_t a = hist[0], b = hist[1], c = hist[2];
  return max(min(a, b), min(max(a, b), c));
}

static void imuWrite(uint8_t reg, uint8_t val) { imu.writeRegister(reg, val); }
static uint8_t imuRead(uint8_t reg) { uint8_t v = 0; imu.readRegister(&v, reg); return v; }

static float accelMagnitudeG() {
  float x = imu.readFloatAccelX(), y = imu.readFloatAccelY(), z = imu.readFloatAccelZ();
  return sqrtf(x * x + y * y + z * z);
}

static void printCenti(const char* label, int32_t centi) {
  LOG("%s%ld.%02ld", label, (long)(centi / 100), (long)abs(centi % 100));
}

// ===================================================================== IMU + fall detection
void imuInt1Isr() {
  g_imuIrq = true;
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(g_wakeSem, &woken);
  portYIELD_FROM_ISR(woken);
}

static void initImu() {
  imu.settings.gyroEnabled     = 0;
  imu.settings.accelEnabled    = 1;
  imu.settings.accelRange      = 8;     // keep in sync with XL_*_8G (library scales with this)
  imu.settings.accelSampleRate = 104;
  imu.settings.tempEnabled     = 0;
  if (imu.begin() != 0) { LOG("[IMU] init FAILED\n"); return; }

  imuWrite(imu_reg::CTRL2_G, 0x00);                // gyroscope power-down
  imuWrite(imu_reg::CTRL6_C, CTRL6_XL_LOWPWR);
  imuWrite(imu_reg::CTRL1_XL, XL_52HZ_8G);
  imuWrite(imu_reg::WAKE_UP_DUR, 0x00);            // FF_DUR5 = 0
  imuWrite(imu_reg::FREE_FALL, (uint8_t)((FF_DURATION_SAMPLES << 3) | FF_THRESHOLD_312MG));
  imuWrite(imu_reg::TAP_CFG, 0x81);                // INTERRUPTS_ENABLE | LIR (latched)
  imuWrite(imu_reg::MD1_CFG, 0x10);                // route free-fall to INT1
  imuRead(imu_reg::WAKE_UP_SRC);                   // clear any stale latch

  pinMode(PIN_LSM6DS3TR_C_INT1, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_LSM6DS3TR_C_INT1), imuInt1Isr, RISING);
  g_imuOk = true;
  LOG("[IMU] OK (52 Hz low-power, free-fall IRQ armed)\n");
}

static bool confirmFall() {
  imuWrite(imu_reg::CTRL6_C, CTRL6_XL_HIPERF);
  imuWrite(imu_reg::CTRL1_XL, XL_416HZ_8G);

  float peak = 0.0f;
  uint32_t t0 = millis();
  while (millis() - t0 < FALL_IMPACT_WINDOW_MS) {
    float m = accelMagnitudeG();
    if (m > peak) peak = m;
    delay(2);
  }

  bool impact = peak >= IMPACT_THRESHOLD_G;
  bool still = false;
  RunningStats post;
  if (impact) {
    delay(POST_IMPACT_SETTLE_MS);
    t0 = millis();
    while (millis() - t0 < POST_IMPACT_OBSERVE_MS) { post.add(accelMagnitudeG()); delay(20); }
    still = post.stddev() < POST_IMPACT_STILL_STD_G;
  }

  imuWrite(imu_reg::CTRL1_XL, XL_52HZ_8G);
  imuWrite(imu_reg::CTRL6_C, CTRL6_XL_LOWPWR);

  LOG("[FALL] peak=%ld mg impact=%d post_std=%ld mg still=%d\n",
      (long)(peak * 1000), impact, (long)(post.stddev() * 1000), still);
  return impact && still;
}

// ===================================================================== MAX30102
static void initPpg() {
  if (!ppg.begin(Wire, I2C_SPEED_FAST)) { LOG("[PPG] MAX30102 not found\n"); return; }
  ppg.setup(PPG_LED_BRIGHTNESS, PPG_SAMPLE_AVG, PPG_LED_MODE, PPG_SAMPLE_RATE, PPG_PULSE_WIDTH, PPG_ADC_RANGE);
  ppg.shutDown();
  g_ppgOk = true;
  LOG("[PPG] OK\n");
}

struct Vitals {
  bool worn = false, hrValid = false, spo2Valid = false, motionArtifact = false, aborted = false;
  uint8_t hr = 0, spo2 = 0;
};

// Collects accelerometer motion at ~50 Hz while the PPG runs; returns early if a fall IRQ arrives.
static Vitals measureVitals(RunningStats& motion) {
  Vitals v;
  if (!g_ppgOk) {
    for (int i = 0; i < 25 && !g_imuIrq; ++i) { if (g_imuOk) motion.add(accelMagnitudeG()); delay(PPG_POLL_MS); }
    v.aborted = g_imuIrq;
    return v;
  }

  ppg.wakeUp();
  ppg.clearFIFO();

  // ---- stage 1: wear check (IR reflection DC level)
  uint64_t irSum = 0;
  uint16_t n = 0, used = 0;
  uint32_t t0 = millis();
  while (n < WEAR_CHECK_SAMPLES && millis() - t0 < 1500) {
    if (g_imuIrq) { ppg.shutDown(); v.aborted = true; return v; }
    delay(PPG_POLL_MS);
    if (g_imuOk) motion.add(accelMagnitudeG());
    ppg.check();
    while (ppg.available() && n < WEAR_CHECK_SAMPLES) {
      uint32_t ir = ppg.getFIFOIR();
      ppg.nextSample();
      if (n++ >= WEAR_SETTLE_SAMPLES) { irSum += ir; used++; }
    }
  }
  uint32_t irDc = used ? (uint32_t)(irSum / used) : 0;
  v.worn = irDc > WEAR_IR_THRESHOLD;
  LOG("[PPG] wear check IR_DC=%lu -> %s\n", (unsigned long)irDc, v.worn ? "WORN" : "NOT WORN");
  if (!v.worn) { ppg.shutDown(); return v; }

  // ---- stage 2: 4 s PPG window
  uint32_t irMin = UINT32_MAX, irMax = 0;
  uint64_t irTotal = 0;
  n = 0;
  t0 = millis();
  while (n < PPG_BUFFER_LEN && millis() - t0 < PPG_WINDOW_TIMEOUT) {
    if (g_imuIrq) { ppg.shutDown(); v.aborted = true; return v; }
    delay(PPG_POLL_MS);
    if (g_imuOk) motion.add(accelMagnitudeG());
    ppg.check();
    while (ppg.available() && n < PPG_BUFFER_LEN) {
      g_redBuf[n] = ppg.getFIFORed();
      g_irBuf[n]  = ppg.getFIFOIR();
      irMin = min(irMin, g_irBuf[n]);
      irMax = max(irMax, g_irBuf[n]);
      irTotal += g_irBuf[n];
      ppg.nextSample();
      n++;
    }
  }
  ppg.shutDown();
  if (n < PPG_BUFFER_LEN) { LOG("[PPG] window timeout (%u samples)\n", n); return v; }

  // ---- signal quality gates
  float motionStd = motion.stddev();
  float perfusion = (float)(irMax - irMin) / (float)(irTotal / PPG_BUFFER_LEN);
  if (motionStd > MOTION_ARTIFACT_STD_G) {
    v.motionArtifact = true;
    LOG("[PPG] rejected: motion std=%ld mg\n", (long)(motionStd * 1000));
    return v;
  }
  if (perfusion < PERFUSION_MIN || perfusion > PERFUSION_MAX) {
    LOG("[PPG] rejected: perfusion index=%ld ppm\n", (long)(perfusion * 1e6f));
    return v;
  }

  int32_t spo2 = 0, hr = 0;
  int8_t spo2Valid = 0, hrValid = 0;
  maxim_heart_rate_and_oxygen_saturation(g_irBuf, PPG_BUFFER_LEN, g_redBuf, &spo2, &spo2Valid, &hr, &hrValid);
  LOG("[PPG] raw HR=%ld(%d) SpO2=%ld(%d) PI=%ld ppm\n", (long)hr, hrValid, (long)spo2, spo2Valid, (long)(perfusion * 1e6f));

  if (hrValid && hr >= HR_MIN && hr <= HR_MAX) {
    v.hrValid = true;
    v.hr = pushMedian(g_hrHist, g_hrHistN, (uint8_t)hr);
  }
  if (spo2Valid && spo2 >= SPO2_MIN && spo2 <= SPO2_MAX) {
    v.spo2Valid = true;
    v.spo2 = pushMedian(g_spo2Hist, g_spo2HistN, (uint8_t)spo2);
  }
  return v;
}

// ===================================================================== TMP117
static void initTmp() {
  if (!tmp117.begin(TMP117_I2CADDR_DEFAULT, &Wire)) { LOG("[TMP] TMP117 not found\n"); return; }
  tmp117.setAveragedSampleCount(TMP117_AVERAGE_8X);  // 8x averaging = 125 ms conversion
  tmp117.setMeasurementMode(TMP117_MODE_SHUTDOWN);   // ~150 nA between cycles
  g_tmpOk = true;
  LOG("[TMP] OK\n");
}

static bool readSkinTemp(int16_t& centi) {
  if (!g_tmpOk) return false;
  tmp117.setMeasurementMode(TMP117_MODE_ONE_SHOT);   // one conversion, then auto-shutdown
  sensors_event_t e;
  if (!tmp117.getEvent(&e)) return false;            // blocks until data-ready
  float c = e.temperature;
  if (c < SKIN_TEMP_MIN_C || c > SKIN_TEMP_MAX_C) return false;
  centi = (int16_t)lroundf(c * 100.0f);
  return true;
}

// ===================================================================== battery
// XIAO nRF52840: VBAT -> 1M / 510k divider -> P0.31 (PIN_VBAT), divider enabled by VBAT_ENABLE = LOW.
static uint8_t readBatteryPercent(uint16_t& mv) {
  analogReference(AR_INTERNAL_2_4);
  analogReadResolution(12);
  uint32_t acc = 0;
  for (int i = 0; i < 16; ++i) acc += analogRead(PIN_VBAT);
  float vadc = (acc / 16.0f) * 2.4f / 4096.0f;
  mv = (uint16_t)(vadc * (1000.0f + 510.0f) / 510.0f * 1000.0f);

  // Typical 1-cell LiPo open-circuit curve (light load). Reads high while charging.
  static const uint16_t curveMv[]  = {4200, 4100, 4000, 3900, 3800, 3750, 3700, 3600, 3500, 3300};
  static const uint8_t  curvePct[] = { 100,   90,   78,   62,   42,   30,   18,    8,    3,    0};
  if (mv >= curveMv[0]) return 100;
  for (size_t i = 1; i < sizeof(curveMv) / sizeof(curveMv[0]); ++i) {
    if (mv >= curveMv[i]) {
      return (uint8_t)(curvePct[i] + (uint32_t)(mv - curveMv[i]) * (curvePct[i - 1] - curvePct[i]) /
                                         (curveMv[i - 1] - curveMv[i]));
    }
  }
  return 0;
}

// ===================================================================== BLE
static void initBle() {
  Bluefruit.autoConnLed(false);
  Bluefruit.begin();
  Bluefruit.setTxPower(BLE_TX_POWER_DBM);
  Bluefruit.setName("CheckBit-Band");
  Bluefruit.Advertising.setType(BLE_GAP_ADV_TYPE_NONCONNECTABLE_SCANNABLE_UNDIRECTED);
  Bluefruit.Advertising.restartOnDisconnect(false);
  Bluefruit.ScanResponse.addName();
  LOG("[BLE] OK\n");
}

static cb::Payload buildPayload() {
  cb::Payload p{};
  p.magic   = cb::MAGIC;
  p.version = cb::PROTO_VERSION;
  p.seq     = ++g_seq;

  uint8_t f = 0;
  if (g_state.worn)           f |= cb::FLAG_WORN;
  if (g_fallRepeatLeft > 0)   f |= cb::FLAG_FALL;
  if (g_state.hrValid)        f |= cb::FLAG_HR_VALID;
  if (g_state.spo2Valid)      f |= cb::FLAG_SPO2_VALID;
  if (g_state.tempValid)      f |= cb::FLAG_TEMP_VALID;
  if (g_state.motionArtifact) f |= cb::FLAG_MOTION_ARTIFACT;
  if (g_state.battery < cb::LOW_BATTERY_PERCENT) f |= cb::FLAG_LOW_BATTERY;
  if (!g_ppgOk || !g_tmpOk || !g_imuOk)          f |= cb::FLAG_SENSOR_FAULT;
  p.flags = f;

  p.heart_rate      = g_state.hrValid ? g_state.hr : 0;
  p.spo2            = g_state.spo2Valid ? g_state.spo2 : 0;
  p.skin_temp_centi = g_state.tempValid ? g_state.tempCenti : cb::TEMP_INVALID;
  p.activity_level  = g_state.activity;
  p.battery_percent = g_state.battery;
  uint32_t inactiveMin = (millis() - g_lastMovementMs) / 60000UL;
  p.inactivity_min  = (uint16_t)(inactiveMin > 0xFFFF ? 0xFFFF : inactiveMin);
  p.fall_event_id   = g_fallEventId;
  cb::seal(p);
  return p;
}

static void broadcast(bool urgent) {
  cb::Payload p = buildPayload();
  uint8_t mfg[cb::MFG_DATA_LEN];
  mfg[0] = (uint8_t)(cb::COMPANY_ID & 0xFF);
  mfg[1] = (uint8_t)(cb::COMPANY_ID >> 8);
  memcpy(&mfg[2], &p, sizeof(p));

  Bluefruit.Advertising.stop();
  Bluefruit.Advertising.clearData();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addManufacturerData(mfg, sizeof(mfg));
  uint16_t itv = urgent ? ADV_FALL_INTERVAL : ADV_NORMAL_INTERVAL;
  Bluefruit.Advertising.setInterval(itv, itv);
  Bluefruit.Advertising.start(urgent ? ADV_FALL_SECONDS : ADV_NORMAL_SECONDS);  // auto-stops

  LOG("[BLE] %s adv seq=%u flags=0x%02X payload:", urgent ? "URGENT" : "normal", p.seq, p.flags);
  for (size_t i = 0; i < sizeof(mfg); ++i) LOG(" %02X", mfg[i]);
  LOG("\n");
}

// ===================================================================== cycle handlers
static void handleImuEvent() {
  uint8_t src = imuRead(imu_reg::WAKE_UP_SRC);  // reading clears the latched INT1
  if (!(src & WU_SRC_FF_IA)) return;
  g_lastMovementMs = millis();
  LOG("[IMU] free-fall detected -> verifying impact\n");

  bool fall = confirmFall();
  imuRead(imu_reg::WAKE_UP_SRC);
  g_imuIrq = false;                             // ignore re-triggers during verification
  if (!fall) { LOG("[FALL] not confirmed\n"); return; }

  g_fallEventId++;
  g_fallRepeatLeft = FALL_REPEAT_CYCLES;
  LOG("[FALL] *** CONFIRMED *** event_id=%u\n", g_fallEventId);
  broadcast(true);
}

static uint8_t classifyActivity(float stdG) {
  if (stdG >= ACT_VIGOROUS_STD_G) return cb::ACT_VIGOROUS;
  if (stdG >= ACT_MODERATE_STD_G) return cb::ACT_MODERATE;
  if (stdG >= ACT_LIGHT_STD_G)    return cb::ACT_LIGHT;
  return cb::ACT_REST;
}

// Returns false if aborted by a fall interrupt (caller re-runs it right after).
static bool runMeasurementCycle() {
  RunningStats motion;
  Vitals v = measureVitals(motion);
  if (v.aborted) return false;

  if (!v.worn) { g_hrHistN = 0; g_spo2HistN = 0; }

  int16_t tempCenti = cb::TEMP_INVALID;
  bool tempOk = readSkinTemp(tempCenti);
  uint16_t mv = 0;
  uint8_t batt = readBatteryPercent(mv);
  uint8_t act = classifyActivity(motion.stddev());
  if (act >= cb::ACT_LIGHT) g_lastMovementMs = millis();

  g_state.worn           = v.worn;
  g_state.hrValid        = v.hrValid;
  g_state.spo2Valid      = v.spo2Valid;
  g_state.motionArtifact = v.motionArtifact;
  g_state.hr             = v.hr;
  g_state.spo2           = v.spo2;
  g_state.tempValid      = tempOk;
  g_state.tempCenti      = tempCenti;
  g_state.activity       = act;
  g_state.battery        = batt;

  broadcast(false);
  if (g_fallRepeatLeft > 0) g_fallRepeatLeft--;

  LOG("[CYCLE] worn=%d HR=%u%s SpO2=%u%s ", v.worn, v.hr, v.hrValid ? "" : "(inv)", v.spo2, v.spo2Valid ? "" : "(inv)");
  if (tempOk) printCenti("T=", tempCenti); else LOG("T=inv");
  LOG("C act=%s motion=%ld mg batt=%u%% (%u mV) inactive=%lu min\n",
      cb::activityName(act), (long)(motion.stddev() * 1000), batt, mv,
      (unsigned long)((millis() - g_lastMovementMs) / 60000UL));
  return true;
}

// ===================================================================== Arduino entry points
void setup() {
#if DEBUG_SERIAL
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);  // never block forever on battery
#endif
  LOG("\n=== CheckBit Wristband (proto v%u) ===\n", cb::PROTO_VERSION);

#ifdef LED_RED
  pinMode(LED_RED, OUTPUT);   digitalWrite(LED_RED, HIGH);    // LEDs are active-low
#endif
#ifdef LED_GREEN
  pinMode(LED_GREEN, OUTPUT); digitalWrite(LED_GREEN, HIGH);
#endif
#ifdef LED_BLUE
  pinMode(LED_BLUE, OUTPUT);  digitalWrite(LED_BLUE, HIGH);
#endif

  // Keep the VBAT divider permanently enabled (LOW). Driving it HIGH exposes P0.31 to VBAT > VDD.
  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, LOW);

  g_wakeSem = xSemaphoreCreateBinary();

  Wire.begin();
  Wire.setClock(400000);

  initImu();
  initPpg();
  initTmp();
  initBle();
  startWatchdog();

  g_lastMovementMs = millis();
  g_nextCycleMs = millis();
}

void loop() {
  feedWatchdog();

  if (g_imuIrq) {
    g_imuIrq = false;
    handleImuEvent();
  }

  if ((int32_t)(millis() - g_nextCycleMs) >= 0) {
    uint32_t start = millis();
    if (runMeasurementCycle()) g_nextCycleMs = start + CYCLE_PERIOD_MS;
  }

  if (g_imuIrq) return;
  int32_t waitMs = (int32_t)(g_nextCycleMs - millis());
  // FreeRTOS tickless idle -> System-ON sleep until timeout or IMU interrupt gives the semaphore.
  if (waitMs > 0) xSemaphoreTake(g_wakeSem, pdMS_TO_TICKS(waitMs));
}
