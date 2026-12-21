// =====================================================================
//  Venom LFR  -  CONTEST build (v15n, FINAL ROUND profile)  + SIMPLE BUTTON LOGIC (same as the working test code)
//  STM32F401 Black Pill | TB6612FNG | 16ch analog MUX | SSD1306 | 5 buttons
//
//  v15n = v15m with a NEW USER-FRIENDLY MENU. Run logic, PID, sensors, flash layout: UNCHANGED.
//
//  CALIBRATION SPIN: ONE full turn clockwise (no anticlockwise, no "range 200" stop rule). The robot ends on the line
//  it started on. Tune with CAL_SPIN_PCT (speed) above autoCalibrate().
//
//  BUTTONS (v15n-b): rewritten to match the small test code that works on the right button (PA8)
//   - pins: LEFT = PB14, RIGHT = PA8
//   - read = plain digitalRead(pin) == LOW (INPUT_PULLUP). No 3-sample vote, no delayMicroseconds
//   - debounce = 8 ms using timestamps (the loop never waits)
//   - NO periodic pinMode re-init (that was a suspect for the PA8 glitch)
//   - hold-repeat 350 ms / 80 ms
//   - waitRelease(): no delay(), 2 s safety timeout (never hangs)
//   - waitExitKey(): result / info screens close with OK or LEFT
//   - every menu / screen handles LEFT, RIGHT and OK (see MENU KEYS)
//   - USE_PWM_FREQ: set to 0 to skip analogWriteFrequency(20000) (test code does not have it)
//
//  NEW MENU (v15n):
//   HOME screen (status: battery, calibration, priority, turbo ...)
//        UP / DOWN = scroll (view only)   OK / RIGHT = main menu   LEFT = QUICK menu
//   MAIN: RUN, Calibration, Track, Drive, Tools, Settings, SAVE (last)
//     Track ..... Priority, T/branch, Gap, White zone, Finish / stop
//     Drive ..... Presets, Speed, PID, Turbo, Turns, Brake, Stability, Race/Learn
//     Tools ..... Sensor view, Motor test, Button test, Lap stats, Run report, Run graph, Battery info
//     Settings .. Sensor, Motor, Start, Battery, Reset
//   - a small dot at the LEFT of a row = this value (or something inside this group) is NOT saved yet
//   - the title shows where you are:  Drive > Turbo
//
//  MENU KEYS (same in every menu):
//   UP / DOWN    = move cursor (on edit screens: +10 / -10)
//   RIGHT        = open group  /  value +
//   LEFT         = value -     /  on a "< Back" or action row = go back  (on MAIN = home screen)
//   OK           = open group / run action / next choice / big edit screen
//
//  v15m changes (kept):
//   - ALL_BLACK_MS 70 -> 100 (crossing bars no longer cause a false stop)
//   - ALL-BLACK stop is skipped inside a White zone (inverted zone)
//   - bar / finish-slow block never SPEEDS UP the robot (min(JUNCTION_SPEED, currentBase))
//   - OVERSHOOT GUARD: |error| large -> turbo off + MIN speed
//   - turbo limited to BASE + 25 (no more jump to MAX)
//   - earlier corner brake (drop 5, 60 ms), SPEED_CORNER_ERR 900
//   - SAVE_MAGIC changed -> CALIBRATE + SAVE once again after upload
//
//  MENU CHECKLIST before run:
//   Track 1: Priority = RIGHT | T/branch = IGNORE | White zone = OFF
//   Track 2: White zone = ON  | T/branch = IGNORE
//   (all of these are in: Track)
//   Calibrate on THIS track paper | Turbo = ON | put the robot ON the line, then RUN
// =====================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define USE_FLASH_SAVE 1        // set 0 if flash save gives compile error
#define FIND_LINE_SPIN 0        // 0 = NO spinning before the run (robot must be placed on the line)
#define USE_PWM_FREQ   1        // 1 = analogWriteFrequency(20000). Set 0 if the RIGHT button (PA8 / TIM1) still misbehaves

// ---------------- Pins ----------------
#define PWMA PB6
#define AIN1 PB5
#define AIN2 PB4
#define STBY PB12
#define BIN1 PB3
#define BIN2 PA15
#define PWMB PB7

#define I2C_SCL PB8
#define I2C_SDA PB9

#define BTN_UP    PB13
#define BTN_LEFT  PB14
#define BTN_OK    PB15
#define BTN_RIGHT PA8
#define BTN_DOWN  PA9

#define MUX_SIG PA1
#define MUX_S0  PA2
#define MUX_S1  PA3
#define MUX_S2  PA4
#define MUX_S3  PA5

#define BAT_PIN PB1

// ---------------- Config ----------------
#define NUM_SENSORS      16
#define MOTOR_A_DIR       (cfg.flipA ? -1 : 1)   // A = LEFT
#define MOTOR_B_DIR       (cfg.flipB ? -1 : 1)   // B = RIGHT

#define CAL_SPEED       cfg.calSpd
#define CAL_MIN_MS    2200
#define CAL_MAX_MS    6000
#define FIND_MS       4000
#define FIND_SPEED  CAL_SPEED
#define WIDE_SUM      7000
// speed-track tuning profile
#define SPEED_TRACK 1
// track has ONLY straight lines and 90 degree corners: junction / loop / bar / white-zone logic is OFF
#define SIMPLE_TRACK 0
const float SPEED_CORNER_ERR = 900.0f;   // v15m: lost this far off-centre = corner
// IGNORE (jmode 0): T / + bars never steer the robot. TAKE (jmode 1) and inside a loop they are taken like a branch.
#define IGNORE_T_JUNCTION   (cfg.jmode == 0 && !loopMode)
// HARD T IGNORE: 1 = in IGNORE mode a T / + bar is NEVER taken, never times out and never slows the robot early.
//                0 = old v15m behaviour (set 0 to go back instantly)
#define HARD_T_IGNORE 1

// ---- LOOP PASS (tuned sensitivity) ----
const float LOOP_DEG_PER_PWM_S = 3.7f;
const float LOOP_DEG         = 250.0f;
const float LOOP_ENTRY_DEG   = 35.0f;
const float LOOP_WIN_DEG     = 80.0f;
const int   LOOP_STRAIGHT_PWM = 10;
const float LOOP_LEAK        = 0.996f;
const unsigned long LOOP_EV_GAP_MS     = 180;
const unsigned long LOOP_CALM_MS       = 450;
const unsigned long LOOP_MODE_MAX_MS   = 3500;
const unsigned long LOOP_COOL_MS       = 1200;
const uint8_t LOOP_MAX_EV    = 6;

// ---- junction priority ----
enum Priority : uint8_t { PRIO_CENTER = 0, PRIO_LEFT = 1, PRIO_RIGHT = 2 };
#define DEFAULT_PRIORITY  PRIO_CENTER
const char *prioNames[3] = {"CENTER", "LEFT", "RIGHT"};

struct Preset {
  int   maxS, baseS, minS;
  float kp, kd, kpT, kdT;
};

// !! field order / types must not change (saved flash layout) !!
struct Settings {
  float kp = 0.030f;
  float ki = 0.000f;
  float kd = 0.55f;
  int   base = 160;
  int   maxSpd = 220;
  int   minSpd = 110;
  bool  invert = false;
  bool  reverse = false;
  uint8_t priority = DEFAULT_PRIORITY;
  uint16_t gapMs = 350;
  uint8_t  jmode = 0;           // 0 = IGNORE T bars, 1 = TAKE T bars

  int   deadband  = 300;
  float errF      = 0.30f;
  float dF        = 0.20f;
  int   accel     = 6;
  int   decel     = 15;
  int   slew      = 25;
  int   sharpErr  = 2900;
  int   sharpOut  = 170;
  int   sharpIn   = -80;
  int   pivotFast = 130;
  int   pivotSlow = -90;
  uint16_t cornerMs = 900;
  int   uturnSpd  = 120;
  int   blackTh   = 500;
  uint16_t finishMs = 100;
  uint8_t  stopEnd  = 1;            // ON -> all-black finish box STOP
  int   gapSpd    = 120;
  uint8_t  invOn       = 0;
  uint8_t  invMinBlack = 10;
  uint16_t invHold     = 250;
  uint8_t  flipA      = 0;
  uint8_t  flipB      = 0;
  int      calSpd     = 90;
  uint8_t  startDelay = 0;
  uint8_t  liveTimer  = 0;

  uint8_t  sbOn     = 0;
  int      sbPwr    = 100;
  uint16_t sbMs     = 30;
  int      sbDrop   = 30;
  uint8_t  batOn    = 1;
  uint8_t  batCells = 2;
  float    batRatio = 3.00f;
  int      batWarn  = 15;
  uint8_t  batComp  = 0;

  int      rawErrLim = 2000;
  uint8_t  wideFull  = 14;
  uint8_t  finishCnt = 14;

  float    kpT = 0.016f;
  float    kdT = 0.90f;

  uint8_t  tbOn     = 1;
  int      tbErr    = 250;
  uint16_t tbMs     = 150;
  int      tbExit   = 1000;
  uint8_t  baseEnd  = 30;
  uint8_t  minStart = 60;
  int      lockJump = 2000;
  uint16_t lockHold = 90;
  int      forkSlew = 200;

  Preset   pre[3] = {
    {200, 140, 100, 0.030f, 0.50f, 0.014f, 0.80f},
    {255, 180, 150, 0.030f, 0.55f, 0.016f, 0.90f},
    {255, 170, 120, 0.030f, 0.55f, 0.016f, 0.95f}
  };

  int      tbDead = 80;
  uint8_t  awOn   = 1;
  int      awCut  = 40;
  uint16_t awHold = 600;
};
Settings cfg;
Settings savedCfg;              // RAM copy of what is in flash (SAVE list)
bool calDirty = false;          // calibrated since the last save

#define BASE_SPEED cfg.base
#define MIN_SPEED  cfg.minSpd
#define MAX_SPEED  cfg.maxSpd

enum LineState { LINE_OK, LINE_LOST, LINE_ALL };

struct SaveData {
  uint32_t magic;
  Settings cfg;
  uint16_t minV[NUM_SENSORS];
  uint16_t maxV[NUM_SENSORS];
  uint8_t  calibrated;
  uint32_t crc;                         // must stay last
};

enum Kind : uint8_t { K_ACT, K_SUB, K_F, K_I, K_U16, K_U8, K_B };
struct Item {
  const char *name;
  uint8_t kind;
  uint8_t id;
  void *ptr;
  float step, lo, hi;
  uint8_t dec;
  const char *unit;
  const char *const *labels;
};

Adafruit_SSD1306 oled(128, 64, &Wire, -1, 400000, 400000);

// =====================================================================
//  Tuning constants
// =====================================================================
const float STEP = 7000.0f / (NUM_SENSORS - 1);
float weights[NUM_SENSORS];

const float CURVE_START = 600.0;
const float CURVE_FULL  = 2500.0;
const float D_START     = 150.0;
const float D_FULL      = 900.0;

int         LINE_W      = 4;
int         LINE_W_MAX  = 6;
#define WIDE_FULL ((int)cfg.wideFull)
int         STUB_MIN_W  = 8;
const int   THICK_MAX     = 10;
const int   THICK_CONFIRM = 20;
const float AMBIG_DIFF  = 2800.0;
const unsigned long STUB_CORNER_MS = 300;
#define BLACK_THRESH (cfg.blackTh)

#define ERR_FILTER (cfg.errF)
#define D_FILTER (cfg.dF)
const float CORR_FILTER   = 0.50;
const float CENTER_P      = 0.30f;
#define DEADBAND ((float)cfg.deadband)
#define RAW_ERR_LIMIT ((float)cfg.rawErrLim)
#define ACCEL_STEP (cfg.accel)
const int ACCEL_SOFT   = 3;
#define DECEL_STEP (cfg.decel)
#define WHEEL_SLEW (cfg.slew)
const int INNER_MIN    = 0;

#define SHARP_ERR ((float)cfg.sharpErr)
#define SHARP_OUTER (cfg.sharpOut)
#define SHARP_INNER (cfg.sharpIn)
const int   SHARP_DECEL = 15;

// straight line = turbo (limited to BASE + TURBO_ADD), light curve = BASE, sharp / fork / corner = MIN
#define STRAIGHT_ERR     (fmaxf((float)cfg.tbErr, (float)cfg.deadband + 60.0f))
#define STRAIGHT_MS      ((unsigned long)cfg.tbMs)
#define HARD_BASE_END    ((float)cfg.baseEnd / 100.0f)
#define HARD_MIN_START   ((float)cfg.minStart / 100.0f)
#define TURBO_EXIT_ERR   ((float)cfg.tbExit)
const float TURBO_HARD_IN   = 0.20f;
const float TURBO_HARD_OUT  = 0.40f;
const int   TURBO_ADD       = 25;       // v15m: turbo = base + 25 at most
// v15m overshoot guard: line this far off-centre -> turbo off + MIN speed
const float OVERSHOOT_SMOOTH = 1500.0f;
const float OVERSHOOT_RAW    = 1800.0f;

// anti-wobble: AW_FLIPS swings (> +-AW_MIN_ERR) inside AW_WINDOW_MS
const float AW_MIN_ERR   = 150.0f;
const unsigned long AW_WINDOW_MS = 500;
const int   AW_FLIPS     = 3;
const float AW_KP_SCALE  = 0.70f;

// line lock
#define LOCK_JUMP     ((float)cfg.lockJump)
#define LOCK_HOLD_MS  ((unsigned long)cfg.lockHold)     // 0 = OFF
#define FORK_SLEW     ((float)cfg.forkSlew)
const float LOCK_SLEW = 140.0f;
const unsigned long LOST_DEBOUNCE_MS = 25;
const unsigned long LOCK_TURBO_OUT_MS = 15;

const int JUNCTION_SPEED = 120;
const unsigned long CHECK_SLOW_MS = 250;
const unsigned long CHECK_RAMP_MS = 400;

// CENTER 3-way boost: only +5 on top of the current base speed, short, only when centred
const int CENTER_BOOST_ADD = 5;                     // base + 5  (100 -> 105, 160 -> 165)
const unsigned long CENTER_BOOST_MS = 120;          // boost duration after 3-way is seen

// finish
#define STOP_AT_END (cfg.stopEnd != 0)
#define FINISH_COUNT ((int)cfg.finishCnt)
#define FINISH_MS ((unsigned long)cfg.finishMs)
// HARD T: a thin full-width T bar must not trigger the finish slow-down (finish box is much longer; stop is still FINISH_MS)
const unsigned long FINISH_SLOW_MS = HARD_T_IGNORE ? 70 : 40;
const unsigned long RESUME_STABLE_MS = 80;
const unsigned long ALL_BLACK_MS = 100;         // v15m: all sensors black this long (after armed, outside white zone) = stop

// side branch
const int BRANCH_CONFIRM = 2;
const unsigned long BRANCH_PENDING_MAX_MS = 700;

// inverted zone (white line on black)
#define INV_MIN_BLACK ((int)cfg.invMinBlack)
const int INV_GAP_MAX   = 5;
const int INV_GAP_MIN   = 2;
const int INV_SIDE_MIN  = 3;
const int INV_CONFIRM   = 2;
#define INV_HOLD_MS ((unsigned long)cfg.invHold)

// gap / corner
const float CORNER_ERR = 1000.0;
#define GAP_MS ((unsigned long)cfg.gapMs)
#define GAP_SPEED (cfg.gapSpd)
const float GAP_STRAIGHT_ERR = 1600.0;
const float GAP_CURVE_HARD   = 0.30;
#define CORNER_PIVOT_MAX_MS ((unsigned long)cfg.cornerMs)
#define PIVOT_FAST (cfg.pivotFast)
#define PIVOT_SLOW (cfg.pivotSlow)
#define UTURN_SPEED (cfg.uturnSpd)
const unsigned long UTURN_MIN_MS = 150;
const unsigned long CORNER_BRAKE_MS = 60;        // v15m: was 40
const int   CORNER_BRAKE_MIN_DROP = 5;           // v15m: was 20
const float GAP_ARC_MIN = 0.08;
const float GAP_ARC_MAX = 0.45;
const unsigned long BAR_END_MS = 150;
const unsigned long UTURN_MAX_MS = 3000;

// back-track (line not found inside the gap time)
const unsigned long BACK_EXTRA_MS = 250;
const unsigned long BACK_SINK_MS  = 50;
const unsigned long BACK_TURN_MS  = 700;
const unsigned long BACK_TURN2_MS = 1400;

const int TURN_SPEED = 110;
const unsigned long TURN_MAX_MS = 1200;

const unsigned long LOOP_US = 3000;

const uint16_t M_EDGES  = 0x8001;
const uint16_t M_CENTER = 0x03C0;
int ARM_COUNT           = 6;
int CENTER_MAX_CNT      = 8;

void setLineWidth(int w) {
  if (w <= 4) { LINE_W = 4; LINE_W_MAX = 6; STUB_MIN_W = 8; ARM_COUNT = 6; CENTER_MAX_CNT = 8; return; }
  LINE_W = w;
  LINE_W_MAX = w + 2;
  STUB_MIN_W = min(w + 4, 13);
  ARM_COUNT = w + 2;
  CENTER_MAX_CNT = w + 4;
}

// ---------------- Modes ----------------
enum Mode { M_PID, M_GAP, M_CORNER, M_UTURN, M_TURN, M_BACK, M_END };
Mode mode = M_PID;

// ---------------- Run variables ----------------
float error = 0, smoothError = 0, previousError = 0;
float integral = 0, derivative = 0, correction = 0, corrPrev = 0;
float hardness = 0;
unsigned long calmSince = 0;
unsigned long slowUntil = 0;
bool lineFound = false;
bool prevFound = false;
bool wasLost = true;
bool armed = false;
bool stubWide = false;
int stubDir = 0;
int lastStubDir = 0;
unsigned long lastStubMs = 0;
int lastDirection = 0;
int activeCount = 0;
int maxRun = 0;
uint16_t mask = 0;
unsigned long lostSince = 0;
unsigned long wideStart = 0;
unsigned long allBlackStart = 0;
int turnDir = 0, turnPhase = 0;
unsigned long turnStart = 0, uStart = 0;
int currentBase = 0;
int curLeft = 0, curRight = 0;
bool botStopped = false;
bool barPending = false;
int  branchEdge = 0;
int  branchCnt = 0;
bool branchPending = false;
int  branchDir = 0;
unsigned long branchMs = 0;
int  invCnt = 0;
unsigned long invLastMs = 0;
bool invZone = false;
float gapK = 0;
unsigned long cornerBrakeUntil = 0;
unsigned long lastBarMs = 0;
int  thickCand = 0, thickCnt = 0;
unsigned long straightSince = 0;
unsigned long straightLastMs = 0;
bool  turboOn = false;
float corrT = 0;
unsigned long lockSince = 0;
float lockVel = 0;
bool  forkNow = false;
bool  threeWayNow = false;               // L+C+R lines visible this loop (for CENTER boost)
unsigned long centerBoostUntil = 0;
int   turnSoft = 0;                      // 0 hard pivot, 1 soft corner turn, 2 soft branch arc
unsigned long awUntil = 0;
unsigned long awWinStart = 0;
int   awCount = 0;
int   awSign = 0;
uint16_t awHitsRun = 0;
unsigned long backStart = 0;
unsigned long backFoundMs = 0;
unsigned long lastSeenMs = 0;
unsigned long resumeSince = 0;
uint8_t backTurn = 0;                    // 0 normal, 1 back-track first sweep, 2 opposite sweep

// ---------------- Sensors ----------------
uint16_t raw[NUM_SENSORS];
uint16_t nval[NUM_SENSORS];
uint16_t minV[NUM_SENSORS];
uint16_t maxV[NUM_SENSORS];
bool calibrated = false;

// =====================================================================
//  LOOP PASS (switched off while SIMPLE_TRACK = 1)
// =====================================================================
struct LoopEv { float acc; int8_t side; };
LoopEv lEv[LOOP_MAX_EV];
uint8_t lEvN = 0;
float loopAcc = 0;
bool  loopMode = false;
int   loopSgn = 1;
unsigned long loopStartMs = 0, loopCoolUntil = 0, loopCalmMs = 0, lEvLastMs = 0;
uint16_t loopsPassed = 0;
bool  sideNow = false;
int   sideDir = 0;

unsigned long forceRightUntil = 0;
const unsigned long FORCE_RIGHT_MS = 380;

int prioDir() {                          // -1 left, +1 right, 0 center
  int base = 0;
  if (millis() < forceRightUntil) return 1;
  if (cfg.priority == PRIO_LEFT)  base = -1;
  if (cfg.priority == PRIO_RIGHT) base = 1;
  if (loopMode) {
    float m = loopSgn * loopAcc;
    for (uint8_t i = 0; i < lEvN; i++) {
      float mi = loopSgn * lEv[i].acc;
      if (mi < LOOP_ENTRY_DEG) continue;
      if (fabsf(m - (mi + 360.0f)) <= LOOP_WIN_DEG) return lEv[i].side;
    }
    return (base != 0) ? base : -loopSgn;
  }
  return base;
}

void loopReset() { loopAcc = 0; loopMode = false; lEvN = 0; }

void loopDone(unsigned long ms) {
  loopReset();
  loopCoolUntil = ms + LOOP_COOL_MS;
  loopsPassed++;
}

void loopUpdate(unsigned long ms) {
  if (SIMPLE_TRACK) return;
  static unsigned long lastMs = 0;
  unsigned long dt = ms - lastMs;
  lastMs = ms;
  if (dt > 20) dt = 20;

  if (mode == M_CORNER || mode == M_TURN || mode == M_UTURN || mode == M_BACK) { loopReset(); return; }
  if (mode != M_PID || !lineFound || !armed) return;
  if (ms < loopCoolUntil) { loopAcc = 0; lEvN = 0; return; }

  int dd = curLeft - curRight;                          // left faster = turning right
  loopAcc += dd * LOOP_DEG_PER_PWM_S * (float)dt * 0.001f;
  loopAcc = constrain(loopAcc, -1500.0f, 1500.0f);
  if (abs(dd) < LOOP_STRAIGHT_PWM) { if (!loopMode) loopAcc *= LOOP_LEAK; }
  else loopCalmMs = ms;

  if (!loopMode) {
    if (sideNow && lEvN < LOOP_MAX_EV && ms - lEvLastMs > LOOP_EV_GAP_MS) {
      lEv[lEvN].acc = loopAcc;
      lEv[lEvN].side = (int8_t)sideDir;
      lEvN++;
      lEvLastMs = ms;
      loopCalmMs = ms;
    }
    if (lEvN > 0 && fabsf(loopAcc) < 30.0f && ms - loopCalmMs > LOOP_CALM_MS) lEvN = 0;
    if (fabsf(loopAcc) >= LOOP_DEG) {
      loopMode = true;
      loopSgn = (loopAcc > 0) ? 1 : -1;
      loopStartMs = ms;
    }
  } else if (ms - loopStartMs > LOOP_MODE_MAX_MS) {
    loopReset();
    loopCoolUntil = ms + LOOP_COOL_MS;
  }
}

uint16_t readMux(uint8_t ch) {
  digitalWrite(MUX_S0, ch & 1);
  digitalWrite(MUX_S1, (ch >> 1) & 1);
  digitalWrite(MUX_S2, (ch >> 2) & 1);
  digitalWrite(MUX_S3, (ch >> 3) & 1);
  delayMicroseconds(6);
  analogRead(MUX_SIG);
  uint16_t a = analogRead(MUX_SIG);
  uint16_t b = analogRead(MUX_SIG);
  return (a + b) >> 1;
}

void readSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) raw[i] = readMux(i);
}

void computeNorm() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    uint8_t idx = cfg.reverse ? (NUM_SENSORS - 1 - i) : i;
    int range = (int)maxV[idx] - (int)minV[idx];
    long v = 0;
    if (range >= 50) {
      v = ((long)raw[idx] - minV[idx]) * 1000L / range;
      v = constrain(v, 0, 1000);
      if (cfg.invert) v = 1000 - v;
    }
    nval[i] = (uint16_t)v;
  }
}

// median background level (brown / grey / uneven surfaces)
long backgroundLevel() {
  uint16_t srt[NUM_SENSORS];
  memcpy(srt, nval, sizeof(srt));
  for (uint8_t i = 1; i < NUM_SENSORS; i++) {
    uint16_t k = srt[i]; int j = i - 1;
    while (j >= 0 && srt[j] > k) { srt[j + 1] = srt[j]; j--; }
    srt[j + 1] = k;
  }
  long bg = ((long)srt[NUM_SENSORS / 2 - 1] + srt[NUM_SENSORS / 2]) / 2;
  if (bg > 500) bg = 0;
  return bg;
}

// analog error -100..+100 (sensor view / find-line only)
long lastLineSum = 0;
LineState getError(float &err) {
  computeNorm();
  long total = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) if (nval[i] >= 100) total += nval[i];
  lastLineSum = total;
  if (total < 300) return LINE_LOST;
  if (total > (long)NUM_SENSORS * 850L) return LINE_ALL;

  long bg = backgroundLevel();

  long sum = 0, wsum = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    long v = (long)nval[i] - bg;
    if (v < 100) v = 0;
    else v = v * 1000L / (1000L - bg);
    sum += v;
    wsum += v * (long)i * 1000L;
  }
  lastLineSum = sum;
  if (sum < 300) return LINE_LOST;
  float pos = (float)wsum / (float)sum;
  float center = (NUM_SENSORS - 1) * 500.0f;
  err = (pos - center) * 100.0f / center;
  return LINE_OK;
}

// ---------------- Motors ----------------
void motorA(int s) {
  s = constrain(s * MOTOR_A_DIR, -255, 255);
  if (s >= 0) { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW); }
  else        { digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH); s = -s; }
  analogWrite(PWMA, s);
}

void motorB(int s) {
  s = constrain(s * MOTOR_B_DIR, -255, 255);
  if (s >= 0) { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); }
  else        { digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH); s = -s; }
  analogWrite(PWMB, s);
}

float pwmScale = 1.0f;                  // battery compensation (only while RUNNING)

void drive(int left, int right) {
  motorA((int)(left * pwmScale));
  motorB((int)(right * pwmScale));
}

void brakeMotors() {                    // short brake, then standby
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH); analogWrite(PWMA, 0);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH); analogWrite(PWMB, 0);
  delay(60);
  digitalWrite(STBY, LOW);
}

int slew(int current, int target) {
  if (target > current + WHEEL_SLEW) return current + WHEEL_SLEW;
  if (target < current - WHEEL_SLEW) return current - WHEEL_SLEW;
  return target;
}

void setMotors(int l, int r, bool smooth = true) {
  if (smooth) {
    l = slew(curLeft, l);
    r = slew(curRight, r);
  }
  curLeft = l;
  curRight = r;
  drive(l, r);
}

void stopMotors() { setMotors(0, 0, false); }

void brakeHard() {                      // active brake (no delay, no standby)
  curLeft = 0; curRight = 0;
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH); analogWrite(PWMA, 255);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH); analogWrite(PWMB, 255);
}

// ----- SMART BRAKE: short reverse pulse before a sharp curve (menu Drive > Brake) -----
unsigned long sbUntil = 0, sbCool = 0;

bool smartBrakeStart(int drop, unsigned long ms) {
  if (!cfg.sbOn || drop < cfg.sbDrop || ms < sbCool) return false;
  sbUntil = ms + cfg.sbMs;
  sbCool  = sbUntil + 400;
  curLeft = 0; curRight = 0;
  drive(-cfg.sbPwr, -cfg.sbPwr);
  return true;
}

// ----- BATTERY monitor (menu Settings > Battery) -----
float batV = 0;
int   batPct = 0;
bool  batValid = false;                 // false = no divider connected
bool  batInit = false;

int batPercentOf(float v) {             // Li-ion per cell resting voltage -> %
  float vc = v / (cfg.batCells > 0 ? cfg.batCells : 1);
  static const float tv[9] = {3.30f, 3.50f, 3.60f, 3.70f, 3.80f, 3.90f, 4.00f, 4.10f, 4.20f};
  static const float tp[9] = {0, 5, 15, 30, 50, 65, 80, 92, 100};
  if (vc <= tv[0]) return 0;
  if (vc >= tv[8]) return 100;
  for (int i = 1; i < 9; i++) {
    if (vc <= tv[i]) return (int)(tp[i - 1] + (tp[i] - tp[i - 1]) * (vc - tv[i - 1]) / (tv[i] - tv[i - 1]) + 0.5f);
  }
  return 100;
}

void updateBattery(bool fast) {         // fast = no smoothing
  if (!cfg.batOn) { batValid = false; return; }
  uint32_t s = 0;
  for (uint8_t i = 0; i < 16; i++) s += analogRead(BAT_PIN);
  float pin = ((float)s / 16.0f) * 3.3f / 4095.0f;
  float v = pin * cfg.batRatio;
  if (!batInit || fast) { batV = v; batInit = true; }
  else batV = 0.7f * batV + 0.3f * v;
  batValid = (batV / (cfg.batCells > 0 ? cfg.batCells : 1)) >= 2.0f;
  batPct = batValid ? batPercentOf(batV) : 0;
}

void fmtBatV(char *b, size_t n) {       // "7.9V"
  int t = (int)(batV * 10.0f + 0.5f);
  snprintf(b, n, "%d.%dV", t / 10, t % 10);
}

// ---------------- Buttons (simple, same logic as the working test code) ----------------
// Pressed = pin reads LOW (INPUT_PULLUP). No blocking delay anywhere.
// Debounce is done with timestamps (8 ms), so the loop never waits.
enum { B_UP, B_LEFT, B_OK, B_RIGHT, B_DOWN };
const uint8_t btnPins[5] = {BTN_UP, BTN_LEFT, BTN_OK, BTN_RIGHT, BTN_DOWN};
bool ev[5];
bool prevDown[5];                 // debounced (stable) state
bool lastRaw[5];                  // last raw reading
uint32_t rawChangeMs[5];
uint32_t nextFire[5];

#define BTN_DEBOUNCE_MS      8
#define BTN_FIRST_REPEAT_MS  350
#define BTN_REPEAT_MS        80

static inline bool btnRawPressed(uint8_t pin) {
  return digitalRead(pin) == LOW;
}

void buttonsAsInputs() {
  for (uint8_t i = 0; i < 5; i++) pinMode(btnPins[i], INPUT_PULLUP);
}

void resyncButtons() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < 5; i++) {
    bool d = btnRawPressed(btnPins[i]);
    ev[i] = false;
    prevDown[i] = d;
    lastRaw[i] = d;
    rawChangeMs[i] = now;
    nextFire[i] = now + BTN_FIRST_REPEAT_MS;
  }
}

void btnRecover() {
  buttonsAsInputs();
  resyncButtons();
}

void scanButtons() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < 5; i++) {
    ev[i] = false;
    bool r = btnRawPressed(btnPins[i]);
    if (r != lastRaw[i]) { lastRaw[i] = r; rawChangeMs[i] = now; }

    if (r != prevDown[i]) {
      if (now - rawChangeMs[i] >= BTN_DEBOUNCE_MS) {      // stable long enough
        prevDown[i] = r;
        if (r) { ev[i] = true; nextFire[i] = now + BTN_FIRST_REPEAT_MS; }
      }
    } else if (r && now >= nextFire[i]) {                 // hold = repeat
      ev[i] = true;
      nextFire[i] = now + BTN_REPEAT_MS;
    }
  }
}

// waits until the key is released (no delay(), 2 s safety timeout)
void waitRelease(uint8_t pin) {
  uint32_t t0 = millis(), relSince = 0;
  while (millis() - t0 < 2000) {
    if (btnRawPressed(pin)) relSince = 0;
    else {
      if (relSince == 0) relSince = millis();
      if (millis() - relSince >= 10) break;
    }
  }
  resyncButtons();
}

void waitExitKey() {
  while (!btnRawPressed(BTN_OK) && !btnRawPressed(BTN_LEFT)) { }
  waitRelease(BTN_OK);
  waitRelease(BTN_LEFT);
  btnRecover();
}

// ---------------- Display helper ----------------
void message(const char *l1, const char *l2 = "", uint16_t ms = 1000) {
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 8);  oled.print(l1);
  oled.setCursor(0, 24); oled.print(l2);
  oled.display();
  delay(ms);
}

// OK = yes (true), any other key = no (false)
bool askYes(const char *l1, const char *l2) {
  message(l1, l2, 0);
  oled.setCursor(0, 44); oled.print("Ok=yes  Other=no"); oled.display();
  resyncButtons();
  while (true) {
    scanButtons();
    if (ev[B_OK]) { waitRelease(BTN_OK); resyncButtons(); return true; }
    if (ev[B_UP] || ev[B_LEFT] || ev[B_RIGHT] || ev[B_DOWN]) { resyncButtons(); return false; }
    delay(1);
  }
}

// ---------------- Flash save / load ----------------
uint32_t calcCrc(const SaveData &d) {
  const uint8_t *p = (const uint8_t *)&d;
  uint32_t c = 2166136261u;
  for (size_t i = 0; i < sizeof(SaveData) - sizeof(uint32_t); i++) {
    c ^= p[i];
    c *= 16777619u;
  }
  return c;
}

const uint32_t SAVE_MAGIC = 0x4C46F150u;   // v15m: new magic -> old saved data ignored (calibrate + SAVE again)

static uint32_t flashBase   = 0;
static uint32_t flashSector = 0;
static uint16_t flashKb     = 0;
static char     saveErr[24] = "";

bool flashLocate() {
  flashKb = *(volatile uint16_t *)0x1FFF7A22UL;      // F4: flash size in KB
  switch (flashKb) {
    case 128: flashSector = FLASH_SECTOR_4; flashBase = 0x08010000UL; return true;
    case 256: flashSector = FLASH_SECTOR_5; flashBase = 0x08020000UL; return true;   // F401CC
    case 384: flashSector = 6; flashBase = 0x08040000UL; return true;
    case 512: flashSector = 7; flashBase = 0x08060000UL; return true;   // F401CE
  }
  return false;
}

// FLASH GUARD: the save sector must lie AFTER the end of the program. If the program is so big that it
// reaches the save sector, erasing it would destroy part of the code (buttons / menu break after a save).
#define FLASH_OVERLAP_GUARD 1      // set 0 if the linker says "undefined reference to _sidata"
#if FLASH_OVERLAP_GUARD
extern "C" uint32_t _sidata, _sdata, _edata;
#endif

bool saveAll() {
#if USE_FLASH_SAVE
  saveErr[0] = 0;
  if (!flashLocate()) { snprintf(saveErr, sizeof(saveErr), "flash id %uK", flashKb); return false; }
#if FLASH_OVERLAP_GUARD
  {
    uint32_t imgEnd = (uint32_t)&_sidata + ((uint32_t)&_edata - (uint32_t)&_sdata);
    if (imgEnd > flashBase) { snprintf(saveErr, sizeof(saveErr), "code too big"); return false; }
  }
#endif

  SaveData d;
  memset(&d, 0, sizeof(d));
  d.magic = SAVE_MAGIC;
  d.cfg = cfg;
  memcpy(d.minV, minV, sizeof(minV));
  memcpy(d.maxV, maxV, sizeof(maxV));
  d.calibrated = calibrated ? 1 : 0;
  d.crc = calcCrc(d);

  const uint32_t nWords = (sizeof(SaveData) + 3) / 4;
  uint32_t words[nWords];
  memset(words, 0xFF, sizeof(words));
  memcpy(words, &d, sizeof(d));

  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                         FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

  FLASH_EraseInitTypeDef er;
  er.TypeErase    = FLASH_TYPEERASE_SECTORS;
  er.Sector       = flashSector;
  er.NbSectors    = 1;
  er.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  uint32_t sectorErr = 0;
  if (HAL_FLASHEx_Erase(&er, &sectorErr) != HAL_OK) {
    snprintf(saveErr, sizeof(saveErr), "erase err %lX", (unsigned long)HAL_FLASH_GetError());
    HAL_FLASH_Lock();
    return false;
  }

  for (uint32_t i = 0; i < nWords; i++) {
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, flashBase + i * 4, words[i]) != HAL_OK) {
      snprintf(saveErr, sizeof(saveErr), "write err %lX", (unsigned long)HAL_FLASH_GetError());
      HAL_FLASH_Lock();
      return false;
    }
  }
  HAL_FLASH_Lock();

  SaveData v;                                       // read back and verify
  memcpy(&v, (const void *)flashBase, sizeof(v));
  bool ok = (v.magic == SAVE_MAGIC && v.crc == d.crc && v.crc == calcCrc(v));
  if (!ok) snprintf(saveErr, sizeof(saveErr), "verify fail");
  return ok;
#else
  return false;
#endif
}

void fixSpeeds();        // defined in the menu section

bool loadAll() {
#if USE_FLASH_SAVE
  if (!flashLocate()) return false;
  SaveData d;
  memcpy(&d, (const void *)flashBase, sizeof(d));
  if (d.magic != SAVE_MAGIC || d.crc != calcCrc(d)) return false;
  cfg = d.cfg;
  if (cfg.priority > PRIO_RIGHT) cfg.priority = DEFAULT_PRIORITY;
  if (cfg.gapMs > 1000) cfg.gapMs = 300;
  if (cfg.jmode > 1) cfg.jmode = 0;
  if (cfg.liveTimer > 1) cfg.liveTimer = 0;
  if (cfg.batCells < 1 || cfg.batCells > 4) cfg.batCells = 2;
  if (!(cfg.batRatio >= 1.0f && cfg.batRatio <= 10.0f)) cfg.batRatio = 3.00f;
  if (cfg.rawErrLim < 500 || cfg.rawErrLim > 3500) cfg.rawErrLim = 2000;
  if (cfg.wideFull < 12 || cfg.wideFull > NUM_SENSORS) cfg.wideFull = 14;
  if (cfg.finishCnt < 10 || cfg.finishCnt > NUM_SENSORS) cfg.finishCnt = 14;
  if (cfg.tbOn > 1) cfg.tbOn = 1;
  if (cfg.tbErr < 100 || cfg.tbErr > 800) cfg.tbErr = 250;
  if (cfg.tbMs < 50 || cfg.tbMs > 500) cfg.tbMs = 150;
  if (cfg.tbExit < cfg.tbErr + 100 || cfg.tbExit > 2500) cfg.tbExit = 1000;
  if (cfg.baseEnd < 5 || cfg.baseEnd > 90) cfg.baseEnd = 30;
  if (cfg.minStart < cfg.baseEnd + 5 || cfg.minStart > 100) cfg.minStart = 60;
  if (cfg.lockJump < 600 || cfg.lockJump > 3000) cfg.lockJump = 2000;
  if (cfg.lockHold > 200) cfg.lockHold = 90;
  if (cfg.forkSlew < 50 || cfg.forkSlew > 1000) cfg.forkSlew = 200;
  if (!(cfg.kpT >= 0 && cfg.kpT <= 0.2f)) cfg.kpT = 0.016f;
  if (!(cfg.kdT >= 0 && cfg.kdT <= 5.0f)) cfg.kdT = 0.90f;
  if (cfg.tbDead < 0 || cfg.tbDead > 300) cfg.tbDead = 80;
  if (cfg.awOn > 1) cfg.awOn = 1;
  if (cfg.awCut < 0 || cfg.awCut > 120) cfg.awCut = 40;
  if (cfg.awHold < 100 || cfg.awHold > 2000) cfg.awHold = 600;
  if (cfg.base < 40 || cfg.base > 255) cfg.base = 170;
  if (cfg.minSpd < 30 || cfg.minSpd > 255) cfg.minSpd = 120;
  if (cfg.maxSpd < 60 || cfg.maxSpd > 255) cfg.maxSpd = 230;
  cfg.stopEnd = 1;                                   // all-black STOP always ON
  fixSpeeds();                                       // Min <= Base <= Max
  memcpy(minV, d.minV, sizeof(minV));
  memcpy(maxV, d.maxV, sizeof(maxV));
  calibrated = d.calibrated;
  savedCfg = cfg;
  calDirty = false;
  return true;
#else
  return false;
#endif
}

// ---------------- AUTO calibration (robot spins by itself) ----------------
static uint16_t tMin[NUM_SENSORS], tMax[NUM_SENSORS];
static uint16_t calHist[NUM_SENSORS][64];
static bool polUnsure = false;

void detectPolarity() {
  uint32_t lowM = 0, highM = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int range = (int)tMax[i] - (int)tMin[i];
    if (range < 300) continue;
    int cutLo = tMin[i] + range / 4;
    int cutHi = tMax[i] - range / 4;
    for (uint8_t b = 0; b < 64; b++) {
      int c = b * 64 + 32;
      if (c < cutLo)      lowM  += calHist[i][b];
      else if (c > cutHi) highM += calHist[i][b];
    }
  }
  polUnsure = false;
  if (lowM + highM == 0) { polUnsure = true; return; }
  if (lowM * 100 < highM * 85)      cfg.invert = true;
  else if (highM * 100 < lowM * 85) cfg.invert = false;
  else polUnsure = true;
}

// ---- CALIBRATION SPIN: ONE full turn CLOCKWISE, the robot ends on the line it started on ----
//  - no "range >= 200" stop rule: the robot always makes a whole turn, so every sensor sees line AND floor
//  - the turn is measured with the sensors themselves (the line moving across the sensor bar), no encoder needed
//  - when the line comes back from the other side it is centred under the middle sensors = start position
#define CAL_SPIN_PCT     130     // spin speed = Calibration Speed x this %  (100 = same as before)
#define CAL_SENSOR_DEG   4.5f    // angle between two neighbouring sensors seen from the wheel axle (only used to tell
                                 // "half turn" from "full turn", a rough value is enough)
#define CAL_SPIN_MAX_MS  5000    // safety: longest time of the turn
#define CAL_FALLBACK_MS  2200    // no line under the sensors at the start: plain timed turn (not measured)
#define CAL_CENTER_MS    1800    // safety: max time of the final centring

static void calSample() {                        // one reading -> min / max / histogram
  readSensors();
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (raw[i] < tMin[i]) tMin[i] = raw[i];
    if (raw[i] > tMax[i]) tMax[i] = raw[i];
    calHist[i][raw[i] >> 6]++;
  }
}

static int   calSign = 0;                        // -1 = line reads LOWER than the floor, +1 = HIGHER
static float calContrast = 0;                    // line - floor difference seen at the start

static float calMedianOf(const float *src) {
  float t[NUM_SENSORS];
  memcpy(t, src, sizeof(t));
  for (uint8_t i = 1; i < NUM_SENSORS; i++) {
    float k = t[i]; int j = i - 1;
    while (j >= 0 && t[j] > k) { t[j + 1] = t[j]; j--; }
    t[j + 1] = k;
  }
  return (t[NUM_SENSORS / 2 - 1] + t[NUM_SENSORS / 2]) / 2.0f;
}

// looks at what the sensors see BEFORE the robot moves: is there a line under the middle sensors?
static bool calStartView() {
  float avg[NUM_SENSORS];
  for (uint8_t i = 0; i < NUM_SENSORS; i++) avg[i] = 0;
  for (uint8_t k = 0; k < 6; k++) {
    calSample();
    for (uint8_t i = 0; i < NUM_SENSORS; i++) avg[i] += (float)raw[i];
  }
  for (uint8_t i = 0; i < NUM_SENSORS; i++) avg[i] /= 6.0f;
  float med = calMedianOf(avg);

  float best = 0;
  calSign = 0;
  for (uint8_t i = 5; i <= 10; i++) {
    float d = fabsf(avg[i] - med);
    if (d > best) { best = d; calSign = (avg[i] < med) ? -1 : 1; }
  }
  calContrast = 0;
  if (calSign == 0) return false;
  float v[6];
  for (uint8_t i = 0; i < 6; i++) {
    float x = avg[5 + i] - med;
    v[i] = (calSign < 0) ? -x : x;
  }
  float s3 = 0;
  for (uint8_t r = 0; r < 3; r++) {
    int bi = 0;
    for (int j = 1; j < 6; j++) if (v[j] > v[bi]) bi = j;
    s3 += v[bi];
    v[bi] = -1e9f;
  }
  calContrast = s3 / 3.0f;
  return calContrast >= 150.0f;
}

// where is the line right now? pos = 0..15 (sensor index, 7.5 = centre). false = no (normal) line in view
static bool calLine(float &pos) {
  float f[NUM_SENSORS];
  for (uint8_t i = 0; i < NUM_SENSORS; i++) f[i] = (float)raw[i];
  float med = calMedianOf(f);
  float thr = calContrast * 0.5f, sum = 0, wsum = 0;
  int n = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    float v = (calSign < 0) ? (med - f[i]) : (f[i] - med);
    if (v > thr) { sum += v; wsum += v * (float)i; n++; }
  }
  if (n == 0 || n > 8) return false;
  pos = wsum / sum;
  return true;
}

// 0 = full turn done, 1 = no line at the start (plain timed turn), -2 = cancelled (OK pressed)
static int calRotate(int spd) {
  bool track = calStartView();
  int slow = (spd * 60) / 100;                   // last part of the turn is slower = more exact stop
  if (slow < 70)  slow = 70;
  if (slow > spd) slow = spd;

  uint32_t t0 = millis(), tl = t0;
  float phi = 0;                                 // estimated turned angle in degrees (clockwise)
  float wHold = 0;                               // measured turning speed, deg/s
  float wp = 0, wt = 0, S = 0, lastPos = 0, prevOff = 0;
  bool lastVis = false, fin = false;
  int sgn = 0;                                   // +1 / -1: which way the line moves along the sensor index

  while (millis() - t0 < CAL_SPIN_MAX_MS) {
    if (!digitalRead(BTN_OK)) return -2;
    uint32_t now = millis();
    uint32_t el = now - t0;
    float dt = (float)(now - tl);
    tl = now;

    int base = fin ? slow : spd;
    int s = (el < 150) ? (int)((long)base * (long)el / 150L) : base;
    drive(s, -s);                                // clockwise
    calSample();

    if (!track) {
      if (el >= CAL_FALLBACK_MS) break;
      continue;
    }

    float pos = 0;
    bool vis = calLine(pos);

    if (vis && lastVis) {                        // line seen twice in a row: measure how far it moved
      float d = pos - lastPos;
      if (fabsf(d) < 1.5f) {
        if (sgn == 0) {
          S += d;
          if (el > 100 && fabsf(S) > 0.8f) sgn = (S > 0) ? 1 : -1;
        } else {
          float dphi = (float)sgn * d * CAL_SENSOR_DEG;
          phi += dphi; wp += dphi; wt += dt;
        }
      }
    } else if (!vis && sgn != 0) {               // line out of view: keep counting with the measured speed
      phi += wHold * dt / 1000.0f;
    }
    if (wt >= 40.0f) {                           // update the measured turning speed every 40 ms
      float w = wp / (wt / 1000.0f);
      if (w > 20.0f) wHold = (wHold <= 0) ? w : (0.6f * wHold + 0.4f * w);
      wp = 0; wt = 0;
    }

    // line comes back at the end of the sensor bar after (almost) a full turn -> final approach.
    // (a line BEHIND the robot shows up after about half a turn: that one is ignored, phi is still small)
    if (!fin && vis && !lastVis && sgn != 0 && phi > 270.0f && fabsf(pos - 7.5f) >= 4.0f) {
      fin = true;
      prevOff = 0;
    }
    if (fin && vis) {
      float off = pos - 7.5f;                    // 0 = line under the middle of the sensor bar = start position
      if (fabsf(off) < 1.0f || (prevOff != 0 && off * prevOff < 0)) break;
      prevOff = off;
    }
    if (phi > 440.0f) break;                     // safety: should be home long ago

    lastVis = vis;
    lastPos = pos;
  }
  return track ? 0 : 1;
}

// small correction at the end: put the line exactly under the middle sensors
static void calCenter() {
  memcpy(minV, tMin, sizeof(minV));              // getError() needs the new min / max and polarity
  memcpy(maxV, tMax, sizeof(maxV));
  detectPolarity();

  uint32_t t0 = millis(), lostMs = 0, lastMs = t0;
  while (millis() - t0 < CAL_CENTER_MS) {
    if (!digitalRead(BTN_OK)) break;
    uint32_t now = millis();
    readSensors();
    float e = 0;
    LineState st = getError(e);
    if (st == LINE_OK) {
      lostMs = 0;
      if (fabsf(e) < 6.0f) break;                // centred
      int sp = 55 + (int)(fminf(fabsf(e), 40.0f) * 0.8f);      // slower when close
      if (e > 0) drive(sp, -sp);                 // line on the right -> turn clockwise
      else       drive(-sp, sp);
    } else if (st == LINE_LOST) {
      lostMs += now - lastMs;                    // line out of view -> turn back clockwise
      if (lostMs > 900) break;
      drive(60, -60);
    } else {
      break;
    }
    lastMs = now;
  }
  drive(0, 0);
}

bool autoCalibrate() {
  waitRelease(BTN_OK);
  message("Auto Calibrate", "Hands Off! Starting", 1200);

  for (uint8_t i = 0; i < NUM_SENSORS; i++) { tMin[i] = 4095; tMax[i] = 0; }
  memset(calHist, 0, sizeof(calHist));

  message("Calibrating...", "Robot Is Spinning", 0);
  oled.setCursor(0, 40); oled.print("Ok = Cancel"); oled.display();

  digitalWrite(STBY, HIGH);
  bool cancelled = false;

  int spin = (CAL_SPEED * CAL_SPIN_PCT) / 100;
  if (spin < 60)  spin = 60;
  if (spin > 180) spin = 180;

  int r = calRotate(spin);                       // one full turn, clockwise
  if (r == -2) {
    cancelled = true;
  } else {
    drive(0, 0);
    delay(80);
    if (r == 0) calCenter();                     // line tracked: fine centring
  }
  brakeMotors();

  if (cancelled) { waitRelease(BTN_OK); message("Cancelled", "", 800); return false; }

  memcpy(minV, tMin, sizeof(minV));
  memcpy(maxV, tMax, sizeof(maxV));
  uint8_t bad = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++)
    if (maxV[i] < minV[i] || (maxV[i] - minV[i]) < 200) bad++;
  calibrated = (bad < NUM_SENSORS / 2);
  if (!calibrated) { message("Calibration Fail", "Check Line / Sensors", 1500); return false; }
  calDirty = true;

  detectPolarity();
  return true;
}

void recoverDisplay();   // defined lower down

// saves ONLY the calibration (+ auto Invert); unsaved menu values stay unsaved
bool saveCalibration() {
  Settings now = cfg;
  cfg = savedCfg;
  cfg.invert = now.invert;
  message("Saving...", "Please Wait", 0);
  bool ok = saveAll();
  recoverDisplay();
  cfg = now;
  if (ok) { savedCfg.invert = now.invert; calDirty = false; }
  return ok;
}

// forget the old track calibration
void resetCalibration() {
  waitRelease(BTN_OK);
  if (!askYes("Reset Calibration?", "For A New Track")) return;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { minV[i] = 0; maxV[i] = 4095; }
  calibrated = false;
  bool ok = saveCalibration();
  message(ok ? "Calibration Reset" : "Reset (Not Saved)", "Now Calibrate", 1300);
  resyncButtons();
}

// runs the calibration and draws the result screen (last two lines = lastA / lastB)
bool calibrateShow(const char *lastA, const char *lastB) {
  if (!autoCalibrate()) return false;

  uint8_t weak = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++)
    if (maxV[i] < minV[i] || (maxV[i] - minV[i]) < 200) weak++;

  bool saved = saveCalibration();

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);  oled.print(weak ? "Calibrated (Weak)" : "Calibration Ok");
  oled.setCursor(0, 12); oled.print("Weak Sensors: "); oled.print(weak);
  oled.setCursor(0, 24);
  if (polUnsure) oled.print("Line? Check Invert");
  else {
    char b[24];
    snprintf(b, sizeof(b), "Invert %s (Auto)", cfg.invert ? "ON" : "OFF");
    oled.print(b);
  }
  oled.setCursor(0, 32); oled.print(saved ? "Saved To Flash" : "Save Failed");
  oled.setCursor(0, 40); oled.print(lastA);
  if (lastB[0]) { oled.setCursor(0, 52); oled.print(lastB); }
  oled.display();
  return true;
}

// calibrate, then OK = RUN now / other key = menu
bool calibrateAndConfirm() {
  if (!calibrateShow("Ok = Run Now", "Other = Menu/Edit")) return false;
  resyncButtons();
  while (true) {
    scanButtons();
    if (ev[B_OK]) return true;
    if (ev[B_UP] || ev[B_LEFT] || ev[B_RIGHT] || ev[B_DOWN]) return false;
    delay(1);
  }
}

// calibrate only -> back to the menu
bool calibrateOnly() {
  if (!calibrateShow("Back To Menu...", "")) return false;
  delay(1200);
  waitRelease(BTN_OK);
  btnRecover();
  return true;
}

// ---------------- Sensor view ----------------
void viewSensors() {
  if (!calibrated) { message("Calibrate First!", "", 1000); return; }
  waitRelease(BTN_OK);
  resyncButtons();
  while (digitalRead(BTN_OK) && digitalRead(BTN_LEFT)) {      // OK or LEFT = back
    uint32_t tRd = micros();
    readSensors();
    uint32_t rdUs = micros() - tRd;
    float e = 0;
    LineState st = getError(e);
    oled.clearDisplay();
    uint8_t w = 128 / NUM_SENSORS;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      uint8_t h = (uint32_t)nval[i] * 40 / 1000;
      oled.fillRect(i * w, 46 - h, w - 1, h, SSD1306_WHITE);
    }
    oled.setCursor(0, 0);  oled.print("OK/< back rd ");
    oled.print(rdUs); oled.print("us");
    oled.setCursor(0, 54);
    if (st == LINE_OK)        { oled.print("err: "); oled.print(e, 1); }
    else if (st == LINE_ALL)  oled.print("all black");
    else                      oled.print("line lost");
    oled.display();
    delay(40);
  }
  waitRelease(BTN_OK);
  waitRelease(BTN_LEFT);
  resyncButtons();
}

// ---------------- Find line before RUN ----------------
static bool looksWrong(LineState st) {
  return st == LINE_ALL || (st == LINE_OK && lastLineSum > WIDE_SUM);
}

// The robot does NOT spin to look for the line (FIND_LINE_SPIN 0).
// It only checks the polarity (Invert) without moving, then the run starts at once.
bool findLine() {
  float e = 0;
  readSensors();
  LineState st = getError(e);
  if (looksWrong(st)) {
    cfg.invert = !cfg.invert;
    readSensors();
    LineState st2 = getError(e);
    // keep the flipped polarity only if it shows a real narrow line
    if (st2 == LINE_OK && !looksWrong(st2)) st = st2;
    else cfg.invert = !cfg.invert;
  }
  if (st != LINE_LOST) return true;

#if !FIND_LINE_SPIN
  return true;                          // no spinning: start the run anyway (put the robot ON the line)
#else
  message("Finding Line", "Spinning...", 0);
  oled.setCursor(0, 40); oled.print("Ok = Cancel"); oled.display();
  uint32_t t0 = millis();
  while (true) {
    uint32_t el = millis() - t0;
    if (el >= FIND_MS) break;
    if (!digitalRead(BTN_OK)) { brakeMotors(); waitRelease(BTN_OK); return false; }
    int s = (el < 250) ? (int)(FIND_SPEED * el / 250) : FIND_SPEED;
    drive(s, -s);
    readSensors();
    st = getError(e);
    if (st == LINE_OK && lastLineSum <= WIDE_SUM) return true;
  }
  brakeMotors();
  message("Line Not Found", "Put Bot On Line", 1500);
  return false;
#endif
}

// =====================================================================
//  Line logic
// =====================================================================

// ---------- JUNCTION LOCK (Y / diamond / square-box / side branches): follow the menu Priority ----------
const int   JCT_CONFIRM       = 2;
const unsigned long JCT_HOLD_MS = 100;
const float JCT_WINDOW        = STEP * 1.2f;
const float JCT_STEP_CENTER   = 25.0f;
const float JCT_STEP_SIDE     = 220.0f;
int jctCnt = 0;
unsigned long jctUntil = 0;
// memory of the last junction: used when the line ends right after it (T / Y end)
const unsigned long JCT_MEMORY_MS   = 280;
const unsigned long JCT_STRAIGHT_MS = 220;
unsigned long jctSeenMs = 0, prioSeenMs = 0;
int  jctExtra = 0;
bool gapFromJct = false;
// STRICT T IGNORE: if the line goes on straight ahead, bars / side boxes / roads are ignored
const unsigned long TG_MAX_MS = HARD_T_IGNORE ? 1500 : 480;   // HARD T: a long / slow T crossing is not given up after 480 ms
float tgHeading = 0, tgWidth = 0;
bool  tgValid = false, tgBlocked = false;
unsigned long tgUntil = 0, tgStart = 0;
unsigned long barSeenMs = 0;
int   barSide = 0;

// ---------- sensor -> digital mask + stub / crossing rejection ----------
void readLine() {
  readSensors();
  computeNorm();
  long bg = backgroundLevel();

  uint16_t m = 0;
  int count = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    long v = (long)nval[i] - bg;
    if (v < 0) v = 0;
    v = v * 1000L / (1000L - bg);
    if (v >= BLACK_THRESH) { m |= (1u << i); count++; }
  }

  // isolated 1-sensor black spots are removed when a wider line is visible (edge sensors are kept)
  if (count >= 2) {
    bool wider = false;
    for (int i = 0; i < NUM_SENSORS - 1; i++) {
      if ((m & (1u << i)) && (m & (1u << (i + 1)))) { wider = true; break; }
    }
    if (wider) {
      uint16_t m2 = m;
      for (int i = 1; i < NUM_SENSORS - 1; i++) {
        if ((m & (1u << i)) && !(m & (1u << (i - 1))) && !(m & (1u << (i + 1)))) m2 &= (uint16_t)~(1u << i);
      }
      if (m2 != m) {
        m = m2;
        count = 0;
        for (int i = 0; i < NUM_SENSORS; i++) if (m & (1u << i)) count++;
      }
    }
  }

  activeCount = count;
  mask = m;

  int run = 0; maxRun = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (m & (1u << i)) { run++; if (run > maxRun) maxRun = run; }
    else run = 0;
  }

  stubWide = false;
  stubDir = 0;
  threeWayNow = false;
  branchEdge = 0;
  forkNow = false;
  sideNow = false;
  sideDir = 0;

  // old line position stays valid through a short dropout (see LOST_DEBOUNCE_MS in handlePID)
  bool haveRef = prevFound || (lastSeenMs != 0 && millis() - lastSeenMs < LOST_DEBOUNCE_MS);

  // ---- INVERTED ZONE: white line on black background (menu: Track > White zone) ----
  {
    int ga = -1, gb = -1;
    if (cfg.invOn && !SIMPLE_TRACK && count >= INV_MIN_BLACK && count < NUM_SENSORS) {
      float iref = haveRef ? error : 0.0;
      float bestD = 1e9;
      int i = 0;
      while (i < NUM_SENSORS) {
        if (!(m & (1u << i))) {
          int a = i;
          while (i < NUM_SENSORS && !(m & (1u << i))) i++;
          int b = i - 1;
          if (a > 0 && b < NUM_SENSORS - 1 && (b - a + 1) >= INV_GAP_MIN && (b - a + 1) <= INV_GAP_MAX) {
            int lr = 0; for (int k = a - 1; k >= 0 && (m & (1u << k)); k--) lr++;
            int rr = 0; for (int k = b + 1; k < NUM_SENSORS && (m & (1u << k)); k++) rr++;
            if (lr >= INV_SIDE_MIN && rr >= INV_SIDE_MIN) {
              float d = fabsf((weights[a] + weights[b]) / 2.0f - iref);
              if (d < bestD) { bestD = d; ga = a; gb = b; }
            }
          }
        } else {
          i++;
        }
      }
    }

    unsigned long nowMs = millis();
    bool inHold = (invLastMs != 0) && (nowMs - invLastMs < INV_HOLD_MS);
    if (ga >= 0) { if (invCnt < INV_CONFIRM) invCnt++; }
    else invCnt = 0;

    if (ga >= 0 && (invCnt >= INV_CONFIRM || inHold)) {
      uint16_t gm = 0;
      for (int k = ga; k <= gb; k++) gm |= (1u << k);
      mask = gm;
      activeCount = gb - ga + 1;
      maxRun = activeCount;

      float c = (weights[ga] + weights[gb]) / 2.0f;
      int lo = (ga > 0) ? ga - 1 : 0;
      int hi = (gb < NUM_SENSORS - 1) ? gb + 1 : NUM_SENSORS - 1;
      float sw = 0, sx = 0;
      for (int k = lo; k <= hi; k++) {
        float vv = 1000.0f - (float)nval[k];
        if (vv < 0) vv = 0;
        sw += vv;
        sx += vv * weights[k];
      }
      if (sw > 0) c = sx / sw;
      c = constrain(c, -3500.0f, 3500.0f);

      error = c;
      lineFound = true;
      prevFound = true;
      if (fabsf(error) > 300) lastDirection = (error < 0) ? -1 : 1;
      invLastMs = nowMs;
      invZone = true;
      return;
    }
    if (!inHold) invZone = false;
  }

  if (count > 0) {
    float ref = haveRef ? error : 0.0;
    float pred = haveRef ? constrain(ref + lockVel, -3500.0f, 3500.0f) : 0.0f;   // where the line should be now
    int pd = prioDir();                             // -1 left, +1 right, 0 center (loop aware)

    // 1) collect all blobs, pick the one nearest to the previous line position
    int bA[NUM_SENSORS / 2 + 1], bB[NUM_SENSORS / 2 + 1], nB = 0;
    int bestA = 0, bestB = 0;
    float bestDist = 1e9;
    bool blobLeft = false, blobRight = false;
    int i = 0;
    while (i < NUM_SENSORS) {
      if (m & (1u << i)) {
        int a = i;
        while (i < NUM_SENSORS && (m & (1u << i))) i++;
        int b = i - 1;
        if (nB < NUM_SENSORS / 2 + 1) { bA[nB] = a; bB[nB] = b; nB++; }
        float pa = weights[a], pb = weights[b];
        float dist;
        if (pred >= pa && pred <= pb) dist = 0;
        else dist = fminf(fabsf(pa - pred), fabsf(pb - pred));
        if (dist < bestDist) { bestDist = dist; bestA = a; bestB = b; }
        if (pb < ref) blobLeft = true;
        if (pa > ref) blobRight = true;
      } else {
        i++;
      }
    }

    // thick line learning (before armed: one steady centred blob wider than a normal line)
    if (!armed) {
      int wb = bestB - bestA + 1;
      float mid = (weights[bestA] + weights[bestB]) / 2.0f;
      if (nB == 1 && wb > LINE_W_MAX && wb <= THICK_MAX && bestA > 0 && bestB < NUM_SENSORS - 1 && fabsf(mid) < 1500) {
        if (abs(wb - thickCand) <= 1) thickCnt++;
        else { thickCand = wb; thickCnt = 1; }
        if (thickCnt >= THICK_CONFIRM) { setLineWidth(thickCand); thickCnt = 0; }
      } else {
        thickCnt = 0;
      }
    }

    // Y-fork (left + right path) -> follow priority side.
    // ESP-style: if center still holds the main line under IGNORE -> never take a side fork (T / box / stub).
    bool forkPicked = false;
    {
      int cBits = 0;
      for (int k = 5; k <= 10; k++) if (m & (1u << k)) cBits++;
      bool centerHolds = (cBits >= 3);
      if (nB >= 2 && blobLeft && blobRight && centerHolds) threeWayNow = true;  // L+C+R for CENTER boost
      bool ignoreFork = IGNORE_T_JUNCTION && (centerHolds || (ref >= weights[bestA] && ref <= weights[bestB]));
      if (pd != 0 && nB >= 2 && blobLeft && blobRight && !ignoreFork) {
        if (pd < 0) { bestA = bA[0];      bestB = bB[0]; }
        else        { bestA = bA[nB - 1]; bestB = bB[nB - 1]; }
        lastStubDir = pd;
        lastStubMs = millis();
        forkPicked = true;
        forkNow = true;
        sideNow = true;
        sideDir = -pd;                              // the path that was NOT taken (loop memory)
      }
    }
    // ONLY the compact fish / infinity shape (blue mark) forces RIGHT.
    if (nB >= 2 && blobLeft && blobRight) {
      int span = bB[nB - 1] - bA[0] + 1;
      bool compactFish = (span >= 6 && span <= 12);
      bool centerAlive  = (ref > weights[3] && ref < weights[NUM_SENSORS - 4]);
      if (compactFish && centerAlive) {
        forceRightUntil = millis() + FORCE_RIGHT_MS;
      }
    }

    // 2) where is the REAL line inside that blob
    int w = bestB - bestA + 1;
    float pa = weights[bestA], pb = weights[bestB];
    float c;

    if (w <= LINE_W_MAX) {
      c = (pa + pb) / 2.0;
      {                                             // analog centroid -> continuous error
        int lo = (bestA > 0) ? bestA - 1 : 0;
        int hi = (bestB < NUM_SENSORS - 1) ? bestB + 1 : NUM_SENSORS - 1;
        float sw = 0, sx = 0;
        for (int k = lo; k <= hi; k++) {
          long vv = (long)nval[k] - bg;
          if (vv < 0) vv = 0;
          vv = vv * 1000L / (1000L - bg);
          sw += (float)vv;
          sx += (float)vv * weights[k];
        }
        if (sw > 0) c = sx / sw;
      }
    } else if (w >= WIDE_FULL) {
      c = ref;                                      // finish square / full bar: hold
      stubWide = true;
      lastBarMs = millis();
      if (pd != 0 && !IGNORE_T_JUNCTION) stubDir = pd;
    } else {
      stubWide = true;                              // line + stub / tick / crossing
      float dA = fabsf(pa - ref);
      float dB = fabsf(pb - ref);

      // ---- ESP-style CENTER-CONTINUES hard ignore ----
      int centerBits = 0;
      for (int k = 5; k <= 10; k++) if (m & (1u << k)) centerBits++;   // 6 middle sensors of 16
      bool centerContinues = (centerBits >= 3) && (ref > weights[4] && ref < weights[NUM_SENSORS - 5]);

      // 3-way (L + C + R): used for CENTER priority speed boost through the junction
      if ((blobLeft || bestA <= 2) && (blobRight || bestB >= NUM_SENSORS - 3) && centerBits >= 3)
        threeWayNow = true;

      if (IGNORE_T_JUNCTION && centerContinues) {
        c = ref;
        lastBarMs = millis();
        stubDir = 0;
        branchEdge = 0;
        branchPending = false;
        forkNow = false;
      } else if (fabsf(dA - dB) < AMBIG_DIFF) {
        if (IGNORE_T_JUNCTION) {
          c = ref;                                  // T / + bar: ignore both sides
          lastBarMs = millis();
        } else if (pd < 0) {
          c = pa + (STEP / 2.0f) * (LINE_W - 1);
          stubDir = -1;
        } else if (pd > 0) {
          c = pb - (STEP / 2.0f) * (LINE_W - 1);
          stubDir = 1;
        } else {
          c = ref;
        }
      } else if (dA < dB) {
        c = pa + (STEP / 2.0f) * (LINE_W - 1);      // line at LEFT end, stub goes right
        stubDir = 1;
        if (bestB == NUM_SENSORS - 1) branchEdge = 1;
      } else {
        c = pb - (STEP / 2.0f) * (LINE_W - 1);      // line at RIGHT end, stub goes left
        stubDir = -1;
        if (bestA == 0) branchEdge = -1;
      }
    }
    c = constrain(c, -3500.0f, 3500.0f);

    // ---- LINE LOCK: stay glued to the line we are following ----
    if (haveRef && mode == M_PID) {
      if (forkPicked) {
        c = ref + constrain(c - ref, -FORK_SLEW, FORK_SLEW);
        lockSince = 0;
      } else if ((w <= LINE_W_MAX || (IGNORE_T_JUNCTION && w < WIDE_FULL)) && LOCK_HOLD_MS > 0) {
        if (fabsf(c - pred) > LOCK_JUMP) {
          unsigned long nm = millis();
          if (lockSince == 0) lockSince = nm;
          if (nm - lockSince < LOCK_HOLD_MS) c = pred;
          else c = ref + constrain(c - ref, -LOCK_SLEW, LOCK_SLEW);
        } else {
          lockSince = 0;
          c = ref + constrain(c - ref, -LOCK_SLEW, LOCK_SLEW);
        }
      } else {
        lockSince = 0;
      }
      lockVel = 0.6f * lockVel + 0.4f * constrain(c - ref, -LOCK_SLEW, LOCK_SLEW);
    } else {
      lockSince = 0;
      lockVel = 0;
    }

    // ---- JUNCTION LOCK (off on a simple track) ----
    if (haveRef && armed && mode == M_PID && !SIMPLE_TRACK) {
      unsigned long nm = millis();
      int realBlobs = 0;
      for (int k = 0; k < nB; k++) if (bB[k] > bA[k]) realBlobs++;
      if (maxRun > LINE_W_MAX || realBlobs >= 2) {
        if (jctCnt < JCT_CONFIRM) jctCnt++;
        if (jctCnt >= JCT_CONFIRM) {
          jctUntil = nm + JCT_HOLD_MS;
          jctSeenMs = nm;
          bool xl = false, xr = false;
          for (int k = 0; k < NUM_SENSORS; k++) {
            if (!(m & (1u << k))) continue;
            if (weights[k] < ref - JCT_WINDOW) xl = true;
            if (weights[k] > ref + JCT_WINDOW) xr = true;
          }
          jctExtra = (xl != xr) ? (xl ? -1 : 1) : 0;
          if ((cfg.priority == PRIO_LEFT && xl) || (cfg.priority == PRIO_RIGHT && xr)) prioSeenMs = nm;
        }
      } else {
        jctCnt = 0;
      }

      if (nm < jctUntil && activeCount < FINISH_COUNT) {
        int side = (cfg.priority == PRIO_LEFT) ? -1 : ((cfg.priority == PRIO_RIGHT) ? 1 : 0);
        bool onSide = false;                        // is there really a path on the priority side?
        for (int k = 0; k < NUM_SENSORS; k++)
          if ((m & (1u << k)) && side * (weights[k] - ref) > JCT_WINDOW) onSide = true;

        int from = 0, to = NUM_SENSORS - 1;
        bool useWindow = (side == 0) || (branchEdge == side);
        if (!useWindow) {                                       // shallow fork: follow the outer path
          if (side < 0) { while (from < NUM_SENSORS - 1 && !(m & (1u << from))) from++; to = min(from + LINE_W - 1, NUM_SENSORS - 1); }
          else          { while (to > 0 && !(m & (1u << to))) to--; from = max(to - LINE_W + 1, 0); }
        }
        float sw = 0, sx = 0;
        for (int k = from; k <= to; k++) {
          if (!(m & (1u << k))) continue;
          if (useWindow && fabsf(weights[k] - ref) > JCT_WINDOW) continue;
          float vv = (float)nval[k] - (float)bg;
          if (vv < 1) vv = 1;
          sw += vv;
          sx += vv * weights[k];
        }
        float target = (sw > 0) ? sx / sw : ref;
        float step = (side == 0) ? JCT_STEP_CENTER : JCT_STEP_SIDE;
        c = ref + constrain(target - ref, -step, step);
        lockVel = 0;
        lockSince = 0;
        if (side != 0) forkNow = true;
        if (side != 0 && onSide && stubWide) stubDir = side;    // line ends here -> turn to the priority side
      }
    }

    // ---- STRICT T IGNORE (only when IGNORE_T_JUNCTION) ----
    if (haveRef && armed && mode == M_PID && !SIMPLE_TRACK && IGNORE_T_JUNCTION && forkPicked) {
      tgHeading = c; tgBlocked = true; tgUntil = 0;     // fork: Priority decides
    } else if (haveRef && armed && mode == M_PID && !SIMPLE_TRACK && IGNORE_T_JUNCTION) {
      unsigned long nm = millis();
      int wideAt = (tgWidth > 0) ? min((int)(tgWidth + 0.5f) + 2, LINE_W_MAX + 1) : LINE_W_MAX + 1;
      int realBlobs = 0;
      for (int n = 0; n < nB; n++) if (bB[n] > bA[n]) realBlobs++;
      bool junction = (maxRun >= wideAt) || (realBlobs >= 2);
      if (!junction) tgBlocked = false;

      bool thin = false, bar = false;
      float thinPos = tgHeading, best = STEP * 2.0f;
      int barA = 0, barB = 0;
      for (int n = 0; n < nB; n++) {
        int wn = bB[n] - bA[n] + 1;
        float pos = (weights[bA[n]] + weights[bB[n]]) / 2.0f;
        if (wn < wideAt) {
          if (fabsf(pos - tgHeading) <= best) { best = fabsf(pos - tgHeading); thinPos = pos; thin = true; }
        } else if (tgHeading >= weights[bA[n]] - STEP && tgHeading <= weights[bB[n]] + STEP) {
          bar = true; barA = bA[n]; barB = bB[n];
        }
      }

      // one-sided stub on the Priority side is taken as a branch (not ignored)
      bool takeBranch = false;
      if (!HARD_T_IGNORE && bar && cfg.priority != PRIO_CENTER) {   // HARD T: IGNORE means ignore, even one-sided stubs
        bool bl = weights[barA] < tgHeading - STEP * 3.0f;
        bool br = weights[barB] > tgHeading + STEP * 3.0f;
        takeBranch = (cfg.priority == PRIO_LEFT) ? (bl && !br) : (br && !bl);
      }
      // HARD T: once ignoring has started, keep ignoring for the hold time even if thin / bar flickers for one loop
      bool active = tgValid && !tgBlocked && (junction || nm < tgUntil) &&
                    (thin || bar || (HARD_T_IGNORE && nm < tgUntil)) && !takeBranch;
      if (active && junction) {
        if (nm >= tgUntil) tgStart = nm;
        tgUntil = nm + JCT_HOLD_MS;
        if (nm - tgStart > TG_MAX_MS) { tgBlocked = true; active = false; tgUntil = 0; }
      }

      if (active) {
        float target = thin ? thinPos : tgHeading;
        c = ref + constrain(target - ref, -45.0f, 45.0f);
        if (bar) {
          bool xl = weights[barA] < tgHeading - STEP * 3.0f;
          bool xr = weights[barB] > tgHeading + STEP * 3.0f;
          if (xl || xr) { barSeenMs = nm; barSide = (xl && xr) ? 0 : (xl ? -1 : 1); }
        }
        stubDir = 0; branchEdge = 0; branchPending = false;
        lastStubMs = 0; prioSeenMs = 0;
        lockVel = 0; lockSince = 0;
        forkNow = false;                    // ignored bar/box must not slow the robot
      } else if (!junction && nm >= tgUntil) {      // clean line: remember position and width
        if (!tgValid) { tgHeading = c; tgValid = true; }
        else tgHeading += 0.07f * (c - tgHeading);
        int wn = bestB - bestA + 1;
        if (wn <= LINE_W_MAX) tgWidth = (tgWidth > 0) ? tgWidth + 0.05f * (wn - tgWidth) : wn;
      }
      if (tgBlocked) tgHeading = c;                 // follow the curve again
    } else if (!(haveRef && armed && mode == M_PID && !SIMPLE_TRACK && IGNORE_T_JUNCTION && forkPicked)) {
      tgValid = false;
    }

    if (stubWide && stubDir != 0 && w >= STUB_MIN_W) {
      lastStubDir = stubDir;
      lastStubMs = millis();
      if (!forkPicked) { sideNow = true; sideDir = stubDir; }
    }

    error = c;
    lineFound = true;
    if (fabsf(error) > 300) lastDirection = (error < 0) ? -1 : 1;
  } else {
    lineFound = false;
    if (lastSeenMs != 0 && millis() - lastSeenMs < LOST_DEBOUNCE_MS)      // short dropout: the line keeps moving
      error = constrain(error + lockVel, -3500.0f, 3500.0f);
  }
  prevFound = lineFound;
}

bool isFinishPattern() {
  if (invZone && invLastMs != 0 && millis() - invLastMs < INV_HOLD_MS) return false;   // black block of an inverted zone is NOT finish
  return (activeCount >= FINISH_COUNT) && ((mask & M_EDGES) == M_EDGES);
}

// ---------- PID ----------
void calculatePID() {
  if (wasLost) {
    smoothError = error;
    previousError = error;
    derivative = 0;
    corrPrev = 0;
    wasLost = false;
  } else if (fabsf(error) > RAW_ERR_LIMIT) {
    smoothError = error;
  } else {
    smoothError = (ERR_FILTER * error) + ((1.0 - ERR_FILTER) * smoothError);
  }

  integral += smoothError;
  integral = constrain(integral, -2000, 2000);

  float rawD = smoothError - previousError;
  derivative = (D_FILTER * rawD) + ((1.0 - D_FILTER) * derivative);
  derivative = constrain(derivative, -800, 800);

  float pErr = smoothError;
  if (fabsf(pErr) <= DEADBAND) pErr *= CENTER_P;
  else pErr -= (pErr > 0 ? DEADBAND : -DEADBAND) * (1.0f - CENTER_P);

  float kpEff = cfg.kp * (1.0 + 0.4 * hardness);
  float rawC = (kpEff * pErr) + (cfg.ki * integral) + (cfg.kd * derivative);

  float lim = currentBase * (0.45 + 0.55 * hardness);
  if (lim < 60) lim = 60;
  rawC = constrain(rawC, -lim, lim);

  correction = (CORR_FILTER * rawC) + ((1.0 - CORR_FILTER) * corrPrev);
  corrPrev = correction;

  previousError = smoothError;
}

// ---------- turn memory ----------
void markHard(float level) {
  if (level > hardness) hardness = level;
  calmSince = 0;
}

void markCheckpoint(unsigned long ms) {
  slowUntil = ms + CHECK_SLOW_MS;
}

void updateHardness(unsigned long ms) {
  float eD = (fabsf(smoothError) - CURVE_START) / (CURVE_FULL - CURVE_START);
  if (eD < 0) eD = 0;
  if (eD > 1) eD = 1;

  float dD = (fabsf(derivative) - D_START) / (D_FULL - D_START);
  if (dD < 0) dD = 0;
  if (dD > 1) dD = 1;

  float inst = (eD > dD) ? eD : dD;

  if (inst >= hardness) {
    hardness = inst;
    calmSince = 0;
    return;
  }

  bool calm = (eD < 0.05) && (dD < 0.25);

  if (!calm) {
    calmSince = 0;
    hardness -= 0.012 * 0.2;
    if (hardness < inst) hardness = inst;
  } else {
    if (calmSince == 0) calmSince = ms;
    if (ms - calmSince >= 70) {
      hardness -= 0.012;
      if (hardness < 0) hardness = 0;
    }
  }
}

bool raceDrive(unsigned long ms, float derivT);

void runPID(unsigned long ms) {
  calculatePID();
  updateHardness(ms);

  // v15m OVERSHOOT GUARD: line far off-centre -> no turbo, MIN speed (hardness 0.7 > Min start)
  if (fabsf(smoothError) > OVERSHOOT_SMOOTH || fabsf(error) > OVERSHOOT_RAW) {
    turboOn = false; straightSince = 0;
    markHard(0.7f);
  }

  // turbo D-term: error change over the last 4 loops (12 ms) -> less sensor noise
  static float eHist[5];
  static uint8_t eIdx = 0;
  eHist[eIdx] = smoothError;
  eIdx = (eIdx + 1) % 5;
  float derivT = (smoothError - eHist[eIdx]) / 4.0f;

  if (ms < sbUntil) {                           // smart brake pulse still running
    curLeft = 0; curRight = 0;
    drive(-cfg.sbPwr, -cfg.sbPwr);
    return;
  }

  if (raceDrive(ms, derivT)) return;

  // ---- TURBO: straight line = BASE + TURBO_ADD with gentle PD ----
  if (ms - straightLastMs > 60) {
    straightSince = 0; turboOn = false; corrT = 0;
    for (uint8_t i = 0; i < 5; i++) eHist[i] = smoothError;
    derivT = 0;
  }   // PID was paused
  straightLastMs = ms;
  float aErr = fabsf(smoothError);
  if (!cfg.tbOn) {
    turboOn = false;
    straightSince = 0;
  } else if (turboOn) {
    if (fabsf(error) > 1600.0f || fabsf(smoothError + derivT * 8.0f) > TURBO_EXIT_ERR ||
        aErr > TURBO_EXIT_ERR || hardness > TURBO_HARD_OUT ||
        (lockSince != 0 && ms - lockSince >= LOCK_TURBO_OUT_MS)) { turboOn = false; straightSince = 0; }
  } else if (aErr < STRAIGHT_ERR && hardness < TURBO_HARD_IN) {
    if (straightSince == 0) straightSince = ms;
    if (ms - straightSince >= STRAIGHT_MS) { turboOn = true; corrT = 0; }
  } else {
    straightSince = 0;
  }

  // ---- ANTI-WOBBLE: left-right swings in turbo -> lower speed + softer Kp for a while ----
  if (cfg.awOn) {
    int s = (smoothError > AW_MIN_ERR) ? 1 : ((smoothError < -AW_MIN_ERR) ? -1 : 0);
    if (s != 0) {
      if (awSign != 0 && s != awSign) {
        if (ms - awWinStart > AW_WINDOW_MS) { awWinStart = ms; awCount = 1; }
        else awCount++;
        if (awCount >= AW_FLIPS && turboOn) {
          awUntil = ms + cfg.awHold;
          awCount = 0;
          awHitsRun++;
        }
      }
      awSign = s;
    }
  }
  bool awActive = cfg.awOn && (ms < awUntil);

  if (turboOn) {
    int   tmax = min(MAX_SPEED, BASE_SPEED + TURBO_ADD);      // v15m: turbo limited to base + 25
    float kpt  = cfg.kpT;
    if (awActive) {
      tmax = max(BASE_SPEED, tmax - cfg.awCut);
      kpt  = cfg.kpT * AW_KP_SCALE;
    }
    float pT = smoothError;                               // turbo dead-zone
    if (fabsf(pT) <= (float)cfg.tbDead) pT = 0;
    else pT -= (pT > 0 ? (float)cfg.tbDead : -(float)cfg.tbDead);

    float boost = 1.0f + fminf(fabsf(smoothError) / 1000.0f, 1.0f);   // soft near centre, firm far out
    float rawT = kpt * boost * pT + cfg.kdT * derivT;
    rawT = constrain(rawT, -90.0f, 90.0f);
    corrT = 0.5f * rawT + 0.5f * corrT;
    currentBase = tmax;
    int tl = constrain(tmax + (int)corrT, INNER_MIN, tmax);
    int tr = constrain(tmax - (int)corrT, INNER_MIN, tmax);
    setMotors(tl, tr);
    return;
  }

  if (fabsf(smoothError) >= SHARP_ERR) {
    markHard(1.0);

    int drop = currentBase - MIN_SPEED;
    currentBase = max(MIN_SPEED, currentBase - SHARP_DECEL);
    if (smartBrakeStart(drop, ms)) return;

    float k = (BASE_SPEED > MIN_SPEED) ? (float)(currentBase - MIN_SPEED) / (BASE_SPEED - MIN_SPEED) : 0;
    if (k < 0) k = 0;
    if (k > 1) k = 1;
    int inner = (int)(SHARP_INNER * (1.0 - k));

    bool fast = currentBase > BASE_SPEED;     // still fast: brake with inner wheel at once
    if (fast) inner = SHARP_INNER;
    if (smoothError < 0) setMotors(inner, SHARP_OUTER, !fast);
    else                 setMotors(SHARP_OUTER, inner, !fast);
    return;
  }

  // ---- speed levels: hardness <= Base end -> BASE, >= Min start -> MIN, smooth in between ----
  float kDen = HARD_MIN_START - HARD_BASE_END;
  if (kDen < 0.05f) kDen = 0.05f;
  float kk = (hardness - HARD_BASE_END) / kDen;
  if (kk < 0) kk = 0;
  if (kk > 1) kk = 1;
  int targetBase = BASE_SPEED - (int)((BASE_SPEED - MIN_SPEED) * kk);
  if (ms < slowUntil && targetBase > JUNCTION_SPEED) targetBase = JUNCTION_SPEED;
  if (targetBase < MIN_SPEED) targetBase = MIN_SPEED;

  // CENTER 3-way boost: only +5, only while the line is centred and the curve is calm (no overshoot)
  if (cfg.priority == PRIO_CENTER && ms < centerBoostUntil && !turboOn &&
      fabsf(smoothError) < DEADBAND * 2.0f && hardness < 0.3f) {
    targetBase = min(targetBase + CENTER_BOOST_ADD, MAX_SPEED);
  }

  if (targetBase < currentBase) {
    int drop = currentBase - targetBase;
    currentBase = max(targetBase, currentBase - DECEL_STEP);
    if (smartBrakeStart(drop, ms)) return;
  } else {
    int step = (ms < slowUntil + CHECK_RAMP_MS) ? ACCEL_SOFT : ACCEL_STEP;
    currentBase = min(targetBase, currentBase + step);
  }

  int leftSpeed  = currentBase + (int)correction;
  int rightSpeed = currentBase - (int)correction;
  leftSpeed  = constrain(leftSpeed,  INNER_MIN, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, INNER_MIN, MAX_SPEED);
  setMotors(leftSpeed, rightSpeed);
}

void startTurn(int dir, unsigned long ms, int soft = 0) {
  turnSoft = soft;
  mode = M_TURN;
  turnDir = dir;
  turnStart = ms;
  turnPhase = 0;
  backTurn = 0;
  if (soft != 0 && loopMode) loopDone(ms);       // turning onto a side line while in a loop = loop exit
}

// ---------- finish check ----------
void checkFinish(unsigned long ms) {
  if (mode == M_END) return;

  // ALL-BLACK AUTO STOP (always on): all (or 15 of 16) sensors black after armed -> stop.
  // v15m: skipped inside a White zone (black block with a white line is NOT the finish).
  bool inWZ = invZone || (invLastMs != 0 && ms - invLastMs < INV_HOLD_MS + 400);
  if (armed && mode != M_UTURN && !inWZ && activeCount >= NUM_SENSORS - 1) {
    if (allBlackStart == 0) allBlackStart = ms;
    if ((ms - allBlackStart) >= ALL_BLACK_MS) {
      mode = M_END;
      brakeHard();
      return;
    }
  } else {
    allBlackStart = 0;
  }

  bool okMode = (mode == M_PID || mode == M_GAP);
  if (!armed || !okMode) { wideStart = 0; return; }

  if (isFinishPattern()) {
    if (wideStart == 0) wideStart = ms;
    if (STOP_AT_END && (ms - wideStart) >= FINISH_MS) {
      mode = M_END;
      brakeHard();
    }
  } else {
    wideStart = 0;
  }
}

// ---------- mode handlers ----------
void handlePID(unsigned long ms) {
  // a full bar (T / +) just ended -> turn to the priority side
  if (barPending && !isFinishPattern() && (!lineFound || activeCount <= CENTER_MAX_CNT)) {
    barPending = false;
    int pd = prioDir();
    if (pd != 0) {
      integral = 0;
      wasLost = true;
      currentBase = MIN_SPEED;
      markHard(1.0);
      startTurn(pd, ms, 1);
      return;
    }
  }

  // side branch: stub over AND main line continues -> turn onto the branch
  if (branchPending) {
    if (ms - branchMs > BRANCH_PENDING_MAX_MS || !lineFound) {
      branchPending = false;
    } else if (maxRun <= LINE_W_MAX && !isFinishPattern()) {
      branchPending = false;
      integral = 0;
      wasLost = true;
      currentBase = MIN_SPEED;
      markHard(1.0);
      startTurn(branchDir, ms, 2);
      return;
    }
  }

  if (!lineFound) {
    // very short dropout (glare, dark spot, dust): keep the last motor command
    if (armed && lastSeenMs != 0 && (ms - lastSeenMs) < LOST_DEBOUNCE_MS) return;

    integral = 0;
    wasLost = true;
    lostSince = ms;
    float hardBefore = hardness;
    markHard(1.0);

    // line ended right after a T bar: LEFT/RIGHT Priority turns at once; CENTER goes straight first
    gapFromJct = false;
    if (armed && barSeenMs != 0 && ms - barSeenMs < JCT_MEMORY_MS) {
      turboOn = false; straightSince = 0;
      int d = (barSide != 0) ? barSide : prioDir();
      if (d != 0) lastDirection = d;
      barSeenMs = 0;
      if (d != 0 && cfg.priority != PRIO_CENTER) {
        cornerBrakeUntil = (currentBase - MIN_SPEED >= CORNER_BRAKE_MIN_DROP) ? ms + CORNER_BRAKE_MS : 0;
        mode = M_CORNER;
        return;
      }
      gapK = 0; gapFromJct = true; cornerBrakeUntil = 0;
      mode = M_GAP;
      return;
    }

    // line ended right after a junction -> the menu Priority decides
    if (armed && jctSeenMs != 0 && ms - jctSeenMs < JCT_MEMORY_MS) {
      turboOn = false; straightSince = 0;
      if (cfg.priority == PRIO_CENTER) {                 // go straight first
        if (jctExtra != 0) lastDirection = jctExtra;     // used only if nothing is found ahead
        gapK = 0;
        gapFromJct = true;
        cornerBrakeUntil = 0;
        mode = M_GAP;
        return;
      }
      if (prioSeenMs != 0 && ms - prioSeenMs < JCT_MEMORY_MS) {   // a path was there -> turn that way
        lastDirection = prioDir();
        cornerBrakeUntil = ms + CORNER_BRAKE_MS;
        mode = M_CORNER;
        return;
      }
    }

    // T-END (IGNORE mode): a long bar (older than the bar memory) ended -> turn
    if (IGNORE_T_JUNCTION && armed && lastBarMs != 0 && ms - lastBarMs < BAR_END_MS) {
      int d = prioDir();
      if (d == 0) d = (lastDirection != 0) ? lastDirection : 1;
      lastBarMs = 0;
      cornerBrakeUntil = (currentBase - MIN_SPEED >= CORNER_BRAKE_MIN_DROP) ? ms + CORNER_BRAKE_MS : 0;
      currentBase = MIN_SPEED;
      startTurn(d, ms, 1);
      return;
    }

    // curve kept inside a gap (straight robot -> 0 -> perfectly straight)
    {
      float gbs = (currentBase > 60) ? (float)currentBase : 60.0f;
      gapK = constrain(correction / gbs, -GAP_ARC_MAX, GAP_ARC_MAX);
      if (fabsf(gapK) < GAP_ARC_MIN) gapK = 0;
    }

    // wide blob right before losing the line = real corner
    bool cornerHint = (lastStubMs != 0) && (ms - lastStubMs < STUB_CORNER_MS);
    if (cornerHint && lastStubDir != 0) lastDirection = lastStubDir;

    // GAP: robot fairly straight, no stub -> go straight over the gap
    // CORNER: wide stub before loss, big error, or already in a curve with |error| >= CORNER_ERR
    bool inCurve = (hardBefore >= GAP_CURVE_HARD);
    // line slipping out sideways at speed = corner, not a gap
    bool sideExit = (fabsf(error) >= 800.0f && error * lockVel > 0 && fabsf(lockVel) >= 40.0f);
    bool cornerNow = cornerHint || sideExit || fabsf(error) >= GAP_STRAIGHT_ERR ||
                     (inCurve && fabsf(error) >= CORNER_ERR);
    turboOn = false; straightSince = 0;
    if (!cornerHint && fabsf(error) >= SPEED_CORNER_ERR) {   // speed track: lost far off-centre = corner
      cornerNow = true;
      lastDirection = (error < 0) ? -1 : 1;
    }
    mode = cornerNow ? M_CORNER : M_GAP;
    if (cornerNow && currentBase - MIN_SPEED >= CORNER_BRAKE_MIN_DROP) cornerBrakeUntil = ms + CORNER_BRAKE_MS;
    else cornerBrakeUntil = 0;
    return;
  }

  lastSeenMs = ms;

  if (SIMPLE_TRACK && stubWide && stubDir != 0) {   // corner arm seen: leave turbo and slow down before the corner
    turboOn = false; straightSince = 0;
    markHard(0.6);
  }

  if (forkNow) {                        // Y-fork: slow down and take the chosen side smoothly
    if (loopMode) loopDone(ms);         // fork taken while in a loop = loop exit
    markHard(0.6);
  }

  if (activeCount <= ARM_COUNT) armed = true;

  // side branch detection (Priority LEFT / RIGHT, or the loop exit side)
  if (armed && !branchPending && prioDir() != 0) {
    if (branchEdge != 0 && branchEdge == prioDir()) {
      if (++branchCnt >= BRANCH_CONFIRM) {
        branchCnt = 0;
        branchPending = true;
        branchDir = prioDir();
        branchMs = ms;
      }
    } else {
      branchCnt = 0;
    }
  }

  // SPEED RULES (armed only):
  //  1) CLEAN center line (one thin blob under the centre, nothing left / right)  -> base + 5
  //  2) side line / stub / bar / 3-way visible (left or right)                    -> plain BASE speed
  //     (no +5 and no turbo while it is seen)
  //  3) complex shape (fork / loop / branch / bar-turn / fish)                    -> MIN speed
  bool sideLines = stubWide || threeWayNow || (activeCount > maxRun);
  bool cleanCenter = (mask & M_CENTER) && fabsf(error) < DEADBAND &&
                     activeCount <= LINE_W_MAX && !sideLines &&
                     !forkNow && !branchPending && !barPending;
  if (armed && cleanCenter && cfg.priority == PRIO_CENTER && prioDir() == 0) {
    centerBoostUntil = ms + CENTER_BOOST_MS;
  } else {
    centerBoostUntil = 0;                           // boost is cancelled the moment anything else is seen
  }
  if (armed && sideLines) {                         // left / right line seen: leave turbo, run at BASE
    turboOn = false; straightSince = 0;
  }
  if (armed && (forkNow || loopMode || branchPending || barPending || ms < forceRightUntil)) {
    turboOn = false; straightSince = 0;
    markHard(0.6);                                  // hardness 0.6 = MIN speed (see Turbo: Min start)
  }

  // Thick black bar / finish-box pattern: slow to junction speed (later stop in checkFinish)
  if (STOP_AT_END && armed && isFinishPattern() && wideStart != 0 && (ms - wideStart) >= FINISH_SLOW_MS) {
    int js = min(JUNCTION_SPEED, currentBase);      // v15m: never speed UP on a bar
    setMotors(js, js, false);
    currentBase = js;
    markHard(0.5);
    if (!IGNORE_T_JUNCTION && prioDir() != 0) barPending = true;    // T / + (not finish) -> turn after it
    return;
  }

  runPID(ms);
}

// GAP: line vanished while going straight -> drive STRAIGHT for GAP_MS.
void handleGap(unsigned long ms) {
  if (lineFound) { mode = M_PID; markHard(0.6); return; }

  if (ms - lostSince < (gapFromJct ? max(GAP_MS, JCT_STRAIGHT_MS) : GAP_MS)) {
    setMotors((int)(GAP_SPEED * (1.0f + gapK)), (int)(GAP_SPEED * (1.0f - gapK)));
    currentBase = GAP_SPEED;
  } else if (!gapFromJct && lastDirection != 0) {
    mode = M_CORNER;
    lostSince = ms;
    cornerBrakeUntil = ms + CORNER_BRAKE_MS;
  } else {
    mode = M_BACK;
    backStart = ms;
    backFoundMs = 0;
  }
}

// BACK-TRACK: reverse along the same path until the old line is under the centre sensors,
// pivot to the last direction, then sweep the OPPOSITE side. Nothing found -> U-turn search.
void handleBack(unsigned long ms) {
  if (lineFound && (mask & M_CENTER) && activeCount <= CENTER_MAX_CNT) {
    if (backFoundMs == 0) backFoundMs = ms;
    if (ms - backFoundMs >= BACK_SINK_MS) {
      int d = (lastDirection != 0) ? lastDirection : ((prioDir() != 0) ? prioDir() : 1);
      integral = 0;
      wasLost = true;
      currentBase = MIN_SPEED;
      markHard(1.0);
      cornerBrakeUntil = 0;
      startTurn(d, ms, 0);
      backTurn = 1;
      return;
    }
  } else {
    backFoundMs = 0;
  }

  if (ms - backStart > GAP_MS + GAP_MS / 2 + BACK_EXTRA_MS) {
    mode = M_UTURN;
    uStart = ms;
    return;
  }

  setMotors((int)(-GAP_SPEED * (1.0f + gapK)), (int)(-GAP_SPEED * (1.0f - gapK)));
  currentBase = MIN_SPEED;
}

void handleCorner(unsigned long ms) {
  if (lineFound && (mask & M_CENTER) && activeCount <= CENTER_MAX_CNT) {
    mode = M_PID;
    markHard(0.7);
    return;
  }

  if (ms - lostSince > CORNER_PIVOT_MAX_MS) {
    mode = M_UTURN;
    uStart = ms;
    return;
  }
  if (ms < cornerBrakeUntil) {          // short hard brake first (acute angle)
    brakeHard();
    currentBase = MIN_SPEED;
    return;
  }
  if (lastDirection < 0)      setMotors(PIVOT_SLOW, PIVOT_FAST);
  else if (lastDirection > 0) setMotors(PIVOT_FAST, PIVOT_SLOW);
  else                        setMotors(100, -100);
  currentBase = MIN_SPEED;
}

void handleUturn(unsigned long ms) {
  unsigned long t = ms - uStart;
  if (t > UTURN_MAX_MS) {
    stopMotors();                       // gave up: wait here until the robot is put back on the line
    // a normal-width line anywhere under the sensors (all-black / air / bar does not count), seen steadily
    bool seen = lineFound && activeCount >= 1 && activeCount <= CENTER_MAX_CNT && maxRun <= CENTER_MAX_CNT;
    if (seen) {
      if (resumeSince == 0) resumeSince = ms;
      if (ms - resumeSince >= RESUME_STABLE_MS) {
        resumeSince = 0;
        mode = M_PID;
        wasLost = true;
        integral = 0;
        currentBase = MIN_SPEED;
        turboOn = false; straightSince = 0; corrT = 0;
        lockVel = 0; lockSince = 0;
        lastSeenMs = 0;
        gapK = 0; cornerBrakeUntil = 0;
        markHard(0.5);
        markCheckpoint(ms);
        return;
      }
    } else {
      resumeSince = 0;
    }
    botStopped = true;                  // line not found -> freeze timer
    return;
  }

  if (t >= UTURN_MIN_MS && lineFound && (mask & M_CENTER) && activeCount <= CENTER_MAX_CNT) {
    mode = M_PID;
    wasLost = true;
    currentBase = MIN_SPEED;
    markHard(0.5);
    markCheckpoint(ms);
    return;
  }

  if (lastDirection < 0) {
    setMotors((int)(UTURN_SPEED * -0.8), UTURN_SPEED);
  } else if (lastDirection > 0) {
    setMotors(UTURN_SPEED, (int)(UTURN_SPEED * -0.8));
  } else {
    setMotors(UTURN_SPEED, -UTURN_SPEED);
  }
}

void handleTurn(unsigned long ms) {
  unsigned long t = ms - turnStart;
  bool centerBlack = lineFound && (mask & M_CENTER);

  unsigned long tLim = TURN_MAX_MS;
  if (backTurn == 1)      tLim = BACK_TURN_MS;
  else if (backTurn == 2) tLim = BACK_TURN2_MS;

  if (t > tLim) {
    if (backTurn == 1) {                                // nothing on this side -> sweep the OTHER side
      backTurn = 2;
      turnDir = -turnDir;
      turnStart = ms;
      turnPhase = 0;
      return;
    }
    backTurn = 0;
    mode = M_UTURN;
    uStart = ms;
    return;
  }
  if (ms < cornerBrakeUntil) {          // short hard brake first (T-end turn)
    brakeHard();
    return;
  }

  if (turnPhase == 0) {
    if (!centerBlack) turnPhase = 1;
  } else {
    if (centerBlack && activeCount <= CENTER_MAX_CNT) {
      backTurn = 0;
      mode = M_PID;
      wasLost = true;
      currentBase = MIN_SPEED;
      markHard(0.5);
      markCheckpoint(ms);
      return;
    }
  }

  int inner = -TURN_SPEED;                              // hard pivot (back-track sweep)
  if (turnSoft == 1)      inner = -TURN_SPEED / 2;      // soft corner turn (T-end / bar end)
  else if (turnSoft == 2) inner =  TURN_SPEED / 3;      // soft arc (branch)
  if (turnDir < 0) setMotors(inner, TURN_SPEED);
  else             setMotors(TURN_SPEED, inner);
}

// ---------- WHITE-ZONE RESCUE (acts ONLY when the white line is lost inside / right after a zone) ----------
unsigned long wzSeenMs = 0, wzBadSince = 0, wzResStart = 0, wzCoolUntil = 0;
int  wzSide = 0;
bool wzRes = false;
const unsigned long WZ_WINDOW_MS = 1500;   // rescue allowed this long after the last white-zone detection
const unsigned long WZ_BAD_MS    = 60;     // bad state must last this long
const unsigned long WZ_FIRST_MS  = 350;    // first sweep side, then the opposite side
const unsigned long WZ_RES_MAX   = 1100;   // give up -> normal code takes over

// true = rescue is driving the motors this loop, false = normal code runs
bool wzRescueStep(unsigned long ms) {
  if (!cfg.invOn || !armed) return false;

  if (invZone) {                                   // normal white-line following: just remember
    wzSeenMs = ms;
    if (fabsf(error) > 300) wzSide = (error < 0) ? -1 : 1;
    wzBadSince = 0;
    if (wzRes) {                                   // white line found again -> back to PID
      wzRes = false;
      mode = M_PID;
      wasLost = true; integral = 0; currentBase = MIN_SPEED;
      turboOn = false; straightSince = 0; corrT = 0;
      lockVel = 0; lockSince = 0; lastSeenMs = 0;
      markHard(0.6f);
    }
    return false;
  }

  if (wzRes) {                                     // sweeping to find the white line
    unsigned long t = ms - wzResStart;
    if (t > WZ_RES_MAX) {                          // not found: old behaviour continues
      wzRes = false; wzSeenMs = 0; wzCoolUntil = ms + 1500;
      return false;
    }
    int d = (wzSide != 0) ? wzSide : ((lastDirection != 0) ? lastDirection : 1);
    if (t >= WZ_FIRST_MS) d = -d;
    int s = cfg.uturnSpd;
    if (d < 0) setMotors(-s, s);
    else       setMotors(s, -s);
    currentBase = MIN_SPEED;
    return true;
  }

  bool okMode = (mode == M_PID || mode == M_GAP || mode == M_CORNER);
  bool bad = (activeCount >= NUM_SENSORS - 1) || !lineFound;
  if (okMode && bad && wzSeenMs != 0 && ms - wzSeenMs < WZ_WINDOW_MS && ms >= wzCoolUntil) {
    if (wzBadSince == 0) wzBadSince = ms;
    if (ms - wzBadSince >= WZ_BAD_MS) {
      wzRes = true; wzResStart = ms; wzBadSince = 0;
      mode = M_PID;
      turboOn = false; straightSince = 0;
      allBlackStart = 0;
      return true;
    }
  } else {
    wzBadSince = 0;
  }
  return false;
}

void resetRunState() {
  mode = M_PID;
  error = smoothError = previousError = 0;
  integral = derivative = correction = corrPrev = 0;
  hardness = 0;
  calmSince = 0; slowUntil = 0;
  lineFound = false; prevFound = false; wasLost = true; armed = false;
  stubWide = false; stubDir = 0; lastStubDir = 0; lastStubMs = 0;
  lastDirection = 0; activeCount = 0; maxRun = 0; mask = 0;
  lostSince = 0;
  wideStart = 0;
  allBlackStart = 0;
  turnDir = 0; turnPhase = 0;
  currentBase = 0; curLeft = 0; curRight = 0;
  barPending = false;
  branchEdge = 0; branchCnt = 0; branchPending = false; branchDir = 0; branchMs = 0;
  invCnt = 0; invLastMs = 0; invZone = false;
  wzSeenMs = 0; wzBadSince = 0; wzResStart = 0; wzCoolUntil = 0; wzSide = 0; wzRes = false;
  sbUntil = 0; sbCool = 0;
  gapK = 0; cornerBrakeUntil = 0; lastBarMs = 0;
  thickCand = 0; thickCnt = 0;
  straightSince = 0; straightLastMs = 0;
  turboOn = false; corrT = 0; lockSince = 0; lockVel = 0; forkNow = false; turnSoft = 0;
  threeWayNow = false; centerBoostUntil = 0;
  awUntil = 0; awWinStart = 0; awCount = 0; awSign = 0; awHitsRun = 0;
  backStart = 0; backFoundMs = 0;
  lastSeenMs = 0; backTurn = 0; resumeSince = 0;
  loopReset(); loopCoolUntil = 0; loopCalmMs = 0; lEvLastMs = 0; loopsPassed = 0;
  sideNow = false; sideDir = 0;
  jctCnt = 0; jctUntil = 0; forceRightUntil = 0;
  jctSeenMs = 0; prioSeenMs = 0; jctExtra = 0; gapFromJct = false;
  tgHeading = 0; tgWidth = 0; tgValid = false; tgBlocked = false; tgUntil = 0; tgStart = 0; barSeenMs = 0; barSide = 0;
  setLineWidth(4);
}

// ---------------- Stopwatch display ----------------
void fmtTime(uint32_t ms, char *b, size_t n) {          // "MM:SS.cc"
  uint32_t totalSec = ms / 1000;
  snprintf(b, n, "%02lu:%02lu.%02lu", (unsigned long)(totalSec / 60),
           (unsigned long)(totalSec % 60), (unsigned long)((ms % 1000) / 10));
}

void drawTimer(uint32_t elapsedMs, bool finished, bool lost = false) {
  char b[16];
  fmtTime(elapsedMs, b, sizeof(b));

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  if (lost)          oled.print("Line Lost! Time Stop");
  else if (finished) oled.print("Finish! Track Time");
  else               oled.print("Running  (Ok=stop)");
  oled.setTextSize(2);
  oled.setCursor(10, 28);
  oled.print(b);
  oled.setTextSize(1);
  oled.setCursor(0, 56);
  if (lost || finished) oled.print("Ok = Menu");
  else                  oled.print("Min : Sec . 1/100");
  oled.display();
}

// =====================================================================
//  race.h  -  live run timer + learning lap + Fibonacci speed ramp
// =====================================================================

// ---------------- Menu values (RAM) ----------------
uint8_t raceMode  = 0;       // 0 OFF, 1 LEARN, 2 RACE
int     raceStart = 100;     // learn / corner approach speed
int     raceBrake = 35;      // brake this early before a learned corner (x1000 distance units)
const char *const raceNames[3] = {"OFF", "LEARN", "RACE"};

const unsigned long FIB_MS  = 30;   // time between two ramp steps
const int           FIB_CAP = 21;   // biggest single step

// ---------------- Track map (RAM only) ----------------
struct Seg { int8_t dir; uint32_t len; };   // straight of 'len', then a corner: -1 L, +1 R, 0 finish
const int MAX_SEG = 64;
Seg  seg[MAX_SEG];
int  nSeg = 0, segIdx = 0;
bool mapReady = false, raceBad = false, inCorner = false;
uint32_t segDist = 0;
static unsigned long raceLastMs = 0, calmFrom = 0, fibLast = 0;
static int sharpCnt = 0, raceSpd = 0, fibA = 1, fibB = 1;

void raceStartRun() {
  segIdx = 0; segDist = 0;
  inCorner = false; raceBad = false;
  sharpCnt = 0; calmFrom = 0; fibA = fibB = 1;
  raceSpd = raceStart;
  raceLastMs = millis();
  if (raceMode == 1) { nSeg = 0; mapReady = false; }
}

static void raceCorner(int8_t dir) {
  if (raceMode == 1) {
    if (nSeg < MAX_SEG - 1) { seg[nSeg].dir = dir; seg[nSeg].len = segDist; nSeg++; }
    else raceBad = true;
  } else if (mapReady && segIdx < nSeg) {
    // wrong side, or far too early = map does not match any more
    if (seg[segIdx].dir != dir || segDist < seg[segIdx].len / 2) raceBad = true;
    segIdx++;
  }
}

// call once per loop, after the mode handlers
void raceUpdate(unsigned long ms) {
  unsigned long dt = ms - raceLastMs;
  raceLastMs = ms;
  if (dt > 20) dt = 20;
  if (raceMode == 0) return;
  if (mode == M_UTURN || mode == M_BACK || mode == M_TURN) { raceBad = true; return; }

  if (!inCorner) {
    int pwm = (curLeft + curRight) / 2 - 30;           // ~30 PWM = wheels do not move
    if (pwm > 0) segDist += (uint32_t)pwm * dt;

    bool sharp = (mode == M_PID && lineFound && fabsf(smoothError) >= 2000.0f);
    sharpCnt = sharp ? sharpCnt + 1 : 0;
    if (mode == M_CORNER || sharpCnt >= 3) {
      int d = (mode == M_CORNER) ? lastDirection : ((smoothError < 0) ? -1 : 1);
      raceCorner(d < 0 ? -1 : 1);
      inCorner = true;
      calmFrom = 0; sharpCnt = 0;
    }
  } else {                                             // corner ends after 80 ms centred
    if (mode == M_PID && lineFound && fabsf(smoothError) < 600.0f) {
      if (calmFrom == 0) calmFrom = ms;
      if (ms - calmFrom >= 80) { inCorner = false; segDist = 0; }
    } else calmFrom = 0;
  }
}

// drives LEARN / RACE. false = let the normal code drive
bool raceDrive(unsigned long ms, float derivT) {
  if (raceMode == 0 || fabsf(smoothError) >= SHARP_ERR) return false;

  bool boost = raceMode == 2 && mapReady && !raceBad && !inCorner && segIdx < nSeg &&
               fabsf(smoothError) < 800.0f && fabsf(derivative) < 300.0f &&
               !(stubWide && stubDir != 0);
  if (boost && seg[segIdx].dir != 0 &&
      segDist + (uint32_t)raceBrake * 1000UL >= seg[segIdx].len) boost = false;

  if (boost) {                                         // 100,101,102,104,107,112,120,133,154...
    if (ms - fibLast >= FIB_MS) {
      fibLast = ms;
      raceSpd = min(MAX_SPEED, raceSpd + min(fibA, FIB_CAP));
      int next = min(fibA + fibB, 1000);
      fibA = fibB; fibB = next;
    }
  } else {
    fibA = fibB = 1;
    raceSpd = max(raceStart, raceSpd - DECEL_STEP);
  }

  turboOn = false;
  currentBase = raceSpd;
  bool fast = raceSpd > raceStart + 15;
  float c = fast ? constrain(cfg.kpT * smoothError + cfg.kdT * derivT, -90.0f, 90.0f) : correction;
  int top = fast ? raceSpd : MAX_SPEED;
  setMotors(constrain(raceSpd + (int)c, INNER_MIN, top),
            constrain(raceSpd - (int)c, INNER_MIN, top));
  return true;
}

// call once when the run is over
void raceEndRun(bool finished, bool lost) {
  if (raceMode == 0) return;
  char s[22];
  if (raceMode == 1) {
    if (lost || raceBad || nSeg == 0) {
      message("Learn Failed", "Run It Again", 1800);
    } else {
      if (finished) { seg[nSeg].dir = 0; seg[nSeg].len = segDist; nSeg++; }
      mapReady = true;
      raceMode = 2;
      int n = 0;
      for (; n < nSeg && n < 20; n++) s[n] = seg[n].dir < 0 ? 'L' : (seg[n].dir > 0 ? 'R' : 'S');
      s[n] = 0;
      message("Learned -> Race", s, 2500);
    }
  } else if (raceBad) {
    message("Map Mismatch", "Learn Again", 1800);
  }
  resyncButtons();
}

// ---------------- Live timer without blocking the loop ----------------
// sends only 16 bytes of the OLED per loop (under 1 ms at 400 kHz)
void timerTick(uint32_t elapsed) {
  static int chunk = -1;
  static uint32_t last = 0;
  if (chunk < 0) {
    if (millis() - last < 100) return;
    last = millis();
    char b[16];
    fmtTime(elapsed, b, sizeof(b));
    oled.fillRect(0, 24, 128, 24, SSD1306_BLACK);
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(2);
    oled.setCursor(10, 28);
    oled.print(b);
    oled.setTextSize(1);
    chunk = 0;
    return;
  }
  uint8_t page = 3 + chunk / 6;                       // pages 3..5, 6 chunks of 16 columns
  uint8_t col  = 10 + (chunk % 6) * 16;
  Wire.beginTransmission(0x3C);
  Wire.write((uint8_t)0x00);
  Wire.write((uint8_t)0x21); Wire.write(col);  Wire.write((uint8_t)(col + 15));
  Wire.write((uint8_t)0x22); Wire.write(page); Wire.write(page);
  Wire.endTransmission();
  Wire.beginTransmission(0x3C);
  Wire.write((uint8_t)0x40);
  Wire.write(oled.getBuffer() + page * 128 + col, 16);
  Wire.endTransmission();
  if (++chunk >= 18) chunk = -1;
}

// ---------------- Lap counter / best time (RAM only) ----------------
uint16_t lapCount = 0;
uint32_t lastLapMs = 0, prevLapMs = 0, bestLapMs = 0;

// ---------------- Run report (last run, RAM only) ----------------
struct RunStats {
  bool     valid;
  uint8_t  endReason;                   // 0 = stopped by OK, 1 = FINISH, 2 = line lost
  uint32_t timeMs;
  uint16_t gaps, gapsOk, corners, uturns, turns, wzones;
  float    maxErr;
  uint32_t loops, sumUs, maxUs, overruns;
  uint32_t turboMs;
  uint16_t turboExits;
  uint16_t awHits;
  uint16_t loopsDone;                   // loop exits taken
};
RunStats rs = {};

// ---------------- Run recorder (last ~30 s, RAM only) ----------------
const int LOG_N = 2048;
const uint8_t LOG_EVERY = 5;              // one sample per 5 loops (~15 ms)
int8_t   logErr[LOG_N];
uint8_t  logFlg[LOG_N];                   // 1 = line lost, 2 = lock rejected a jump, 4 = turbo
uint16_t logHead = 0, logCount = 0;
uint32_t logTotal = 0;
uint8_t  logTick = 0, logPend = 0;

void logReset() { logHead = 0; logCount = 0; logTotal = 0; logTick = 0; logPend = 0; }

void logSample() {
  if (!lineFound)               logPend |= 1;     // flags are collected so short events are kept
  if (lockSince != 0)           logPend |= 2;
  if (mode == M_PID && turboOn) logPend |= 4;
  if (++logTick < LOG_EVERY) return;
  logTick = 0;
  logErr[logHead] = (int8_t)constrain((int)(error / 28.0f), -125, 125);
  logFlg[logHead] = logPend;
  logPend = 0;
  logHead = (logHead + 1) % LOG_N;
  if (logCount < LOG_N) logCount++;
  logTotal++;
}

void drawFinish(uint32_t finalMs, bool newBest) {
  char b[16];
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print("Finish!  Lap "); oled.print(lapCount);
  fmtTime(finalMs, b, sizeof(b));
  oled.setTextSize(2);
  oled.setCursor(10, 12);
  oled.print(b);
  oled.setTextSize(1);
  fmtTime(bestLapMs, b, sizeof(b));
  oled.setCursor(0, 33);
  oled.print("Best "); oled.print(b);
  if (newBest) oled.print(" New!");
  if (lapCount > 1) {
    fmtTime(prevLapMs, b, sizeof(b));
    oled.setCursor(0, 43);
    oled.print("Prev "); oled.print(b);
  }
  oled.setCursor(0, 56); oled.print("Ok = Menu");
  oled.display();
}

// returns true = start anyway
bool batteryOkToRun() {
  if (!cfg.batOn) return true;
  updateBattery(true);
  if (!batValid || batPct >= cfg.batWarn) return true;
  char b[16], l[24];
  fmtBatV(b, sizeof(b));
  snprintf(l, sizeof(l), "%s  %d%%", b, batPct);
  message("Low Battery!", l, 0);
  oled.setCursor(0, 44); oled.print("Ok=run  Other=cancel");
  oled.display();
  resyncButtons();
  while (true) {
    scanButtons();
    if (ev[B_OK]) { waitRelease(BTN_OK); resyncButtons(); return true; }
    if (ev[B_UP] || ev[B_LEFT] || ev[B_RIGHT] || ev[B_DOWN]) { resyncButtons(); return false; }
    delay(1);
  }
}

// ---------------- Run ----------------
void runRobot() {
  if (!calibrated) { message("Calibrate First!", "", 1000); return; }
  message("Running", "Ok = Stop", 0);
  waitRelease(BTN_OK);
  delay(500);

  if (!batteryOkToRun()) return;

  for (int s = cfg.startDelay; s > 0; s--) {         // start countdown (Settings > Start > Start delay)
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    oled.setCursor(0, 0);  oled.print("Starting In...");
    oled.setCursor(0, 56); oled.print("Ok = Cancel");
    oled.setTextSize(3);
    oled.setCursor(56, 22); oled.print(s);
    oled.display();
    oled.setTextSize(1);
    uint32_t t0 = millis();
    while (millis() - t0 < 1000) {
      if (!digitalRead(BTN_OK)) { waitRelease(BTN_OK); resyncButtons(); return; }
      delay(5);
    }
  }

  digitalWrite(STBY, HIGH);
  if (!findLine()) return;              // no spinning, only a polarity check

  pwmScale = 1.0f;                      // battery compensation (Settings > Battery > Batt comp)
  if (cfg.batOn && cfg.batComp) {
    updateBattery(true);
    if (batValid) pwmScale = constrain((cfg.batCells * 4.0f) / batV, 1.0f, 1.3f);
  }

  resetRunState();
  raceStartRun();
  botStopped = false;
  rs = RunStats();
  logReset();
  for (uint8_t k = 0; k < 4; k++) readLine();     // seed the line position -> line lock is active from the very first loop
  uint32_t lastLoopUs = micros();

  uint32_t runStartMs = millis();
  unsigned long tPrevMs = runStartMs;
  bool tPrev = false;
  bool timerFrozen = false;
  uint32_t frozenMs = 0;
  uint32_t pauseStartMs = 0;
  uint32_t pausedTotal = 0;
  drawTimer(0, false);

  while (digitalRead(BTN_OK)) {         // OK = emergency stop
    uint32_t nowUs = micros();
    if (nowUs - lastLoopUs < LOOP_US) continue;
    lastLoopUs = nowUs;

    Mode prevMode = mode;
    bool prevInv = invZone;
    readLine();
    unsigned long ms = millis();
    loopUpdate(ms);

    if (!wzRescueStep(ms)) {
      checkFinish(ms);

      switch (mode) {
        case M_PID:      handlePID(ms);      break;
        case M_GAP:      handleGap(ms);      break;
        case M_CORNER:   handleCorner(ms);   break;
        case M_UTURN:    handleUturn(ms);    break;
        case M_TURN:     handleTurn(ms);     break;
        case M_BACK:     handleBack(ms);     break;
        case M_END:      break;
      }
    }

    if (!timerFrozen) logSample();
    raceUpdate(ms);

    // run report counters
    if (mode != prevMode) {
      if (mode == M_GAP)    rs.gaps++;
      if (mode == M_CORNER) rs.corners++;
      if (mode == M_UTURN)  rs.uturns++;
      if (mode == M_TURN)   rs.turns++;
      if (prevMode == M_GAP && mode == M_PID) rs.gapsOk++;
    }
    if (invZone && !prevInv) rs.wzones++;
    if (mode == M_PID && fabsf(smoothError) > rs.maxErr) rs.maxErr = fabsf(smoothError);
    bool tNow = (mode == M_PID && turboOn);
    if (tNow) rs.turboMs += ms - tPrevMs;
    if (tPrev && !tNow) rs.turboExits++;
    tPrev = tNow;
    tPrevMs = ms;

    // bot moving again (placed on the line by hand) -> resume from the frozen time
    if (timerFrozen && mode != M_UTURN) {
      timerFrozen = false;
      botStopped = false;
      pausedTotal += ms - pauseStartMs;
      drawTimer(ms - runStartMs - pausedTotal, false);
    }
    if (mode == M_END) break;

    // bot stopped because it lost the line -> freeze the stopwatch
    if (botStopped && !timerFrozen) {
      timerFrozen = true;
      pauseStartMs = ms;
      frozenMs = ms - runStartMs - pausedTotal;
      drawTimer(frozenMs, false, true);
    }

    if (!timerFrozen) timerTick(ms - runStartMs - pausedTotal);

    uint32_t usedUs = micros() - nowUs;
    rs.loops++;
    rs.sumUs += usedUs;
    if (usedUs > rs.maxUs) rs.maxUs = usedUs;
    if (usedUs > LOOP_US) rs.overruns++;
  }

  uint32_t finalMs = millis() - runStartMs - pausedTotal;
  bool finished = (mode == M_END);
  rs.valid = true;
  rs.timeMs = timerFrozen ? frozenMs : finalMs;
  rs.endReason = finished ? 1 : (timerFrozen ? 2 : 0);
  rs.awHits = awHitsRun;
  rs.loopsDone = loopsPassed;
  pwmScale = 1.0f;
  brakeMotors();

  if (finished) {
    lapCount++;
    prevLapMs = lastLapMs;
    lastLapMs = finalMs;
    bool newBest = (bestLapMs == 0 || finalMs < bestLapMs);
    if (newBest) bestLapMs = finalMs;
    drawFinish(finalMs, newBest);
    delay(300);
    waitExitKey();                      // OK or LEFT = back to menu
  } else if (timerFrozen) {
    waitRelease(BTN_OK);
    drawTimer(frozenMs, false, true);
    waitExitKey();
  } else {
    waitRelease(BTN_OK);
    resyncButtons();
  }
  raceEndRun(finished, timerFrozen);
  btnRecover();                                         // motors/OLED done — keys ready for menu
}

// ---------------- Menu (grouped sub-menus, v15n user-friendly layout) ----------------
//  UP / DOWN = cursor | RIGHT or OK = open group | LEFT / RIGHT = change value (hold = repeat)
//  OK on a number = big edit screen (LEFT/RIGHT = 1 step, UP/DOWN = 10 steps, OK = done)
//  OK on ON/OFF or a choice = next choice | "< Back" (or LEFT on an action row) = back
//  A dot at the left edge of a row = not saved yet (also shown on a group that contains such a value)
//
//  HOME screen ........... status at a glance. UP / DOWN scroll, OK / RIGHT = main menu, LEFT = Quick menu
//
//  MENU MAP (every setting lives in exactly ONE place; actions may have a shortcut):
//   RUN / Calibration ......... the 2 things used most -> always on top;  SAVE = last row of the main menu
//   Track ..................... Priority, T/branch, Gap, White zone, Finish / stop
//   Drive
//     Presets ................. Load / Store / Edit SAFE, NORMAL, FAST, SMOOTH
//     Speed ................... Base / Min / Max, Accel, Decel, Wheel slew
//     PID ..................... Kp, Ki, Kd, filters, deadband
//     Turbo ................... Turbo on/off, trigger, exit, Turbo Kp / Kd, speed levels
//     Turns ................... Sharp turn, pivot, corner, U-turn
//     Brake ................... Smart brake
//     Stability ............... Line lock + Anti-wobble
//     Race/Learn .............. Race mode, Start speed, Brake distance
//   Tools ..................... Sensor view, Motor test, Button test, Lap stats, Run report, Run graph, Battery info
//   Settings
//     Sensor .................. Black level, Invert, Reverse, Reset calibration
//     Motor ................... Motor direction, Motor test
//     Start ................... Cal speed, Start delay, Live timer
//     Battery ................. Battery info, monitor, Cells, Div ratio, Warn, Batt comp
//     Reset ................... Undo, Reset defaults, Reset presets
//   Quick menu (from HOME: LEFT) . Priority, T/branch, White zone, Turbo, Base speed, Race mode, RUN
enum ActId : uint8_t { ACT_RUN, ACT_CAL, ACT_VIEW, ACT_SAVE, ACT_BACK, ACT_MTEST, ACT_RESET, ACT_BAT, ACT_LAPS, ACT_REPORT,
                       ACT_LOAD0, ACT_LOAD1, ACT_LOAD2, ACT_STORE0, ACT_STORE1, ACT_STORE2,
                       ACT_UNDO, ACT_PRESETRST, ACT_CALRST, ACT_GRAPH, ACT_SMOOTH, ACT_BTEST };
enum GroupId : uint8_t { G_MAIN, G_TRACK, G_DRIVE, G_TOOLS, G_SET,
                         G_PRE, G_PS0, G_PS1, G_PS2,                    // Presets + SAFE / NORMAL / FAST editor
                         G_SPEED, G_PID, G_TURBO, G_TURN, G_BRAKE, G_STAB, G_RACE,
                         G_SENS, G_MOTOR, G_START, G_BATT, G_RST,
                         G_QUICK };                                     // quick menu: opened from HOME (LEFT), last in the list

const char *const offOn[2]    = {"OFF", "ON"};
const char *const jNames[2]   = {"IGNORE", "TAKE"};
const char *const dirNames[2] = {"NORMAL", "FLIP"};

#define IT_ACT(n, a)                {n, K_ACT, a, nullptr, 0, 0, 0, 0, "", nullptr}
#define IT_SUB(n, g)                {n, K_SUB, g, nullptr, 0, 0, 0, 0, "", nullptr}
#define IT_FLT(n, f, st, lo, hi, d) {n, K_F,   0, (void *)&cfg.f, st, lo, hi, d, "", nullptr}
#define IT_INT(n, f, st, lo, hi, u) {n, K_I,   0, (void *)&cfg.f, st, lo, hi, 0, u, nullptr}
#define IT_U16(n, f, st, lo, hi, u) {n, K_U16, 0, (void *)&cfg.f, st, lo, hi, 0, u, nullptr}
#define IT_U8(n, f, st, lo, hi, u)  {n, K_U8,  0, (void *)&cfg.f, st, lo, hi, 0, u, nullptr}
#define IT_CHO(n, f, hi, lab)       {n, K_U8,  0, (void *)&cfg.f, 1, 0, hi, 0, "", lab}
#define IT_BOOL(n, f)               {n, K_B,   0, (void *)&cfg.f, 1, 0, 1, 0, "", offOn}

// ---- MAIN: RUN, Calibration, 4 folders, and SAVE as the very last row ----
const Item mainItems[] = {
  IT_ACT("Run",          ACT_RUN),
  IT_ACT("Calibration",  ACT_CAL),
  IT_SUB("Track",        G_TRACK),
  IT_SUB("Drive",        G_DRIVE),
  IT_SUB("Tools",        G_TOOLS),
  IT_SUB("Settings",     G_SET),
  IT_ACT("Save",         ACT_SAVE),               // always the LAST row: set everything, then scroll down and save
};

// ---- TRACK: everything the pre-run checklist needs ----
const Item trackItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_CHO("Priority",     priority,    2,  prioNames),
  IT_CHO("T Junction",    jmode,       1,  jNames),
  IT_U16("Gap Time",     gapMs,       10, 0,   1000, "ms"),
  IT_INT("Gap Speed",    gapSpd,      5,  0,   255,  ""),
  IT_CHO("White Zone",   invOn,       1,  offOn),
  IT_U8 ("Zone Min Black", invMinBlack, 1,  6,   15,   ""),
  IT_U16("Zone Hold Time", invHold,     25, 50,  1000, "ms"),
  IT_CHO("Stop At End",  stopEnd,     1,  offOn),
  IT_U16("Finish Time",  finishMs,    10, 30,  1000, "ms"),
  IT_U8 ("Finish Count",  finishCnt,   1,  10,  16,   ""),
  IT_U8 ("Full Bar Sensors", wideFull,    1,  12,  16,   ""),
};

// ---- DRIVE: how the robot drives (folders) ----
const Item driveItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_SUB("Presets",      G_PRE),
  IT_SUB("Speed",        G_SPEED),
  IT_SUB("PID",          G_PID),
  IT_SUB("Turbo",        G_TURBO),
  IT_SUB("Turns",        G_TURN),
  IT_SUB("Brake",        G_BRAKE),
  IT_SUB("Stability",    G_STAB),
  IT_SUB("Race And Learn", G_RACE),
};

// ---- TOOLS: tests and results (no settings in here) ----
const Item toolsItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_ACT("Sensor View",  ACT_VIEW),
  IT_ACT("Motor Test",   ACT_MTEST),
  IT_ACT("Button Test",  ACT_BTEST),
  IT_ACT("Lap Statistics", ACT_LAPS),
  IT_ACT("Run Report",   ACT_REPORT),
  IT_ACT("Run Graph",    ACT_GRAPH),
  IT_ACT("Battery Info", ACT_BAT),
};

// ---- SETTINGS: hardware, start-up, battery, reset (folders) ----
const Item setItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_SUB("Sensor",       G_SENS),
  IT_SUB("Motor",        G_MOTOR),
  IT_SUB("Start-Up",      G_START),
  IT_SUB("Battery",      G_BATT),
  IT_SUB("Reset",        G_RST),
};

// ---- PRESETS: load first (most used), then store, then edit ----
const Item preItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_ACT("Load Safe",    ACT_LOAD0),
  IT_ACT("Load Normal",  ACT_LOAD1),
  IT_ACT("Load Fast",    ACT_LOAD2),
  IT_ACT("Load Smooth",  ACT_SMOOTH),
  IT_ACT("Store Safe",   ACT_STORE0),
  IT_ACT("Store Normal", ACT_STORE1),
  IT_ACT("Store Fast",   ACT_STORE2),
  IT_SUB("Edit Safe",    G_PS0),
  IT_SUB("Edit Normal",  G_PS1),
  IT_SUB("Edit Fast",    G_PS2),
};

// preset editors: the 7 values stored in each slot (names carry the slot for the SAVE list)
#define PRESET_EDITOR(arr, tag, k, act)                                    \
  const Item arr[] = {                                                     \
    IT_ACT("< Back", ACT_BACK),                                            \
    IT_INT(tag " Max Speed",  pre[k].maxS,  5,      60, 255, ""),                \
    IT_INT(tag " Base Speed", pre[k].baseS, 5,      40, 255, ""),                \
    IT_INT(tag " Min Speed",  pre[k].minS,  5,      30, 255, ""),                \
    IT_FLT(tag " Kp",   pre[k].kp,    0.005f, 0,  1,    3),                \
    IT_FLT(tag " Kd",   pre[k].kd,    0.05f,  0,  5,    2),                \
    IT_FLT(tag " Turbo Kp", pre[k].kpT,   0.002f, 0,  0.2f, 3),                \
    IT_FLT(tag " Turbo Kd", pre[k].kdT,   0.05f,  0,  5,    2),                \
    IT_ACT("Load Now",  act),                                              \
  }
PRESET_EDITOR(ps0Items, "SAFE", 0, ACT_LOAD0);
PRESET_EDITOR(ps1Items, "NORMAL", 1, ACT_LOAD1);
PRESET_EDITOR(ps2Items, "FAST", 2, ACT_LOAD2);

const Item speedItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_INT("Base Speed",   base,     5,  40,  255, ""),
  IT_INT("Minimum Speed", minSpd,   5,  30,  255, ""),
  IT_INT("Maximum Speed", maxSpd,   5,  60,  255, ""),
  IT_INT("Acceleration Step", accel,    1,  1,   30,  ""),
  IT_INT("Deceleration Step", decel,    1,  1,   50,  ""),
  IT_INT("Wheel Slew Rate", slew,     5,  5,   255, ""),
};

// ---- PID (normal driving only; the Turbo Kp / Kd live in the Turbo group) ----
const Item pidItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_FLT("Kp",           kp,       0.005f, 0,     1,     3),
  IT_FLT("Ki",           ki,       0.001f, 0,     0.1f,  3),
  IT_FLT("Kd",           kd,       0.05f,  0,     5,     2),
  IT_INT("Deadband",     deadband, 25,     0,     1000,  ""),
  IT_FLT("Error Filter",  errF,     0.05f,  0.05f, 1,     2),
  IT_FLT("Slope Filter",  dF,       0.05f,  0.05f, 1,     2),
  IT_INT("Error Limit",   rawErrLim, 100,   500,   3500,  ""),
};

// ---- TURBO: on/off, when it starts / stops, its own PD, and the speed levels ----
const Item turboItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_CHO("Turbo",        tbOn,      1,  offOn),
  IT_INT("Turbo Error",  tbErr,     25, 100, 800,  ""),
  IT_U16("Turbo Time",   tbMs,      10, 50,  500,  "ms"),
  IT_INT("Turbo Exit",   tbExit,    50, 200, 2500, ""),
  IT_FLT("Turbo Kp",     kpT,       0.002f, 0, 0.2f, 3),
  IT_FLT("Turbo Kd",     kdT,       0.05f,  0, 5,    2),
  IT_INT("Turbo Deadband", tbDead,    10, 0,   300,  ""),
  IT_U8 ("Base Speed End", baseEnd,   5,  5,   90,   "%"),
  IT_U8 ("Minimum Start", minStart,  5,  10,  100,  "%"),
};

// ---- TURNS: all corner behaviour ----
const Item turnItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_INT("Sharp Error",  sharpErr,  50, 1500, 3500, ""),
  IT_INT("Sharp Outer",  sharpOut,  5,  0,    255,  ""),
  IT_INT("Sharp Inner",  sharpIn,   5,  -255, 0,    ""),
  IT_INT("Pivot Fast",   pivotFast, 5,  0,    255,  ""),
  IT_INT("Pivot Slow",   pivotSlow, 5,  -255, 255,  ""),
  IT_U16("Corner Time",  cornerMs,  50, 200,  3000, "ms"),
  IT_INT("U-Turn Speed", uturnSpd,  5,  60,   255,  ""),
};

// ---- BRAKE: the smart brake pulse ----
const Item brakeItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_CHO("Smart Brake",  sbOn,      1,  offOn),
  IT_INT("Brake Power",  sbPwr,     5,  20,   255,  ""),
  IT_U16("Brake Time",   sbMs,      5,  5,    100,  "ms"),
  IT_INT("Brake Drop",   sbDrop,    5,  10,   150,  ""),
};

// ---- STABILITY (line lock + anti-wobble): keeps the robot glued to the line and calms zig-zag ----
const Item stabItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_INT("Lock Jump",    lockJump,  100, 600, 3000, ""),
  IT_U16("Lock Hold",    lockHold,  5,  0,   200,  "ms"),
  IT_INT("Fork Slew Rate", forkSlew,  25, 50,  1000, ""),
  IT_CHO("Anti-Wobble",  awOn,      1,  offOn),
  IT_INT("Wobble Cut",   awCut,     5,  0,   120,  ""),
  IT_U16("Wobble Hold",  awHold,    50, 100, 2000, "ms"),
};

// ---- RACE / LEARN (RAM only, not saved) ----
const Item raceItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  {"Race Mode",  K_U8, 0, &raceMode,  1, 0,  2,   0, "", raceNames},
  {"Start Speed", K_I,  0, &raceStart, 5, 40, 255, 0, "", nullptr},
  {"Brake Distance", K_I,  0, &raceBrake, 5, 0,  300, 0, "", nullptr},
};

// ---- SETTINGS > SENSOR: how the sensor is read ----
const Item sensItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_INT("Black Level",  blackTh,   25, 200, 900,  ""),
  IT_BOOL("Invert",      invert),
  IT_BOOL("Reverse",     reverse),
  IT_ACT("Reset Calibration", ACT_CALRST),
};

// ---- SETTINGS > MOTOR ----
const Item motorItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_CHO("Left Motor",    flipA,      1, dirNames),
  IT_CHO("Right Motor",   flipB,      1, dirNames),
  IT_ACT("Motor Test",   ACT_MTEST),
};

// ---- SETTINGS > START ----
const Item startItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_INT("Calibration Speed", calSpd,     5, 50, 200, ""),
  IT_U8 ("Start Delay",  startDelay, 1, 0,  5,   "s"),
  IT_CHO("Live Timer",   liveTimer,  1, offOn),
};

// ---- SETTINGS > BATTERY ----
const Item battItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_ACT("Battery Info", ACT_BAT),
  IT_CHO("Battery Monitor", batOn,     1, offOn),
  IT_U8 ("Cell Count",    batCells,  1, 1,  4,   "S"),
  IT_FLT("Divider Ratio", batRatio,  0.01f, 1, 10, 2),
  IT_INT("Warning Below", batWarn,   5, 0,  50,  "%"),
  IT_CHO("Compensation",  batComp,   1, offOn),
};

// ---- SETTINGS > RESET ----
const Item rstItems[] = {
  IT_ACT("< Back",         ACT_BACK),
  IT_ACT("Undo Changes",   ACT_UNDO),        // back to the last SAVE
  IT_ACT("Reset Defaults", ACT_RESET),       // factory values
  IT_ACT("Reset Presets",  ACT_PRESETRST),   // SAFE / NORMAL / FAST back to factory
};

// ---- QUICK MENU (HOME screen, UP): the few things changed most often between runs.
//      Same variables as in the other groups (no copies). It is skipped in the SAVE list. ----
const Item quickItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_ACT("Run",          ACT_RUN),
  IT_CHO("Priority",     priority,    2,  prioNames),
  IT_CHO("T Junction",    jmode,       1,  jNames),
  IT_CHO("White Zone",   invOn,       1,  offOn),
  IT_CHO("Turbo",        tbOn,        1,  offOn),
  IT_INT("Base Speed",   base,        5,  40,  255, ""),
  {"Race Mode",  K_U8, 0, &raceMode,  1, 0,  2,   0, "", raceNames},
};

struct Menu { const char *title; const Item *items; uint8_t count; };
#define MENU_OF(t, a) {t, a, (uint8_t)(sizeof(a) / sizeof(a[0]))}
const Menu menus[] = {                    // order = GroupId   (title = short name used in the "Drive > Turbo" path)
  MENU_OF("Venom LFR",           mainItems),
  MENU_OF("Track",               trackItems),
  MENU_OF("Drive",               driveItems),
  MENU_OF("Tools",               toolsItems),
  MENU_OF("Settings",            setItems),
  MENU_OF("Presets",             preItems),
  MENU_OF("Safe",                ps0Items),
  MENU_OF("Normal",              ps1Items),
  MENU_OF("Fast",                ps2Items),
  MENU_OF("Speed",               speedItems),
  MENU_OF("PID",                 pidItems),
  MENU_OF("Turbo",               turboItems),
  MENU_OF("Turns",               turnItems),
  MENU_OF("Brake",               brakeItems),
  MENU_OF("Stability",           stabItems),
  MENU_OF("Race And Learn",      raceItems),
  MENU_OF("Sensor",              sensItems),
  MENU_OF("Motor",               motorItems),
  MENU_OF("Start-Up",            startItems),
  MENU_OF("Battery",             battItems),
  MENU_OF("Reset",               rstItems),
  MENU_OF("Quick Menu",          quickItems),
};
const uint8_t MENU_COUNT = sizeof(menus) / sizeof(menus[0]);

// navigation state: every group remembers where it was opened from, so "back" works at any depth
int  curMenu = G_MAIN;
int  sel = 0;
int  menuTop = 0;
uint8_t parentMenu[MENU_COUNT];           // group that opened this group
int     parentSel[MENU_COUNT];            // cursor row in that parent (restored on back)
bool onHome = true;                       // true = HOME status screen is shown, false = a menu

// ---- value helpers ----
bool isValue(const Item &it) { return it.kind >= K_F; }

float getVal(const Item &it) {
  switch (it.kind) {
    case K_F:   return *(float *)it.ptr;
    case K_I:   return (float)*(int *)it.ptr;
    case K_U16: return (float)*(uint16_t *)it.ptr;
    case K_U8:  return (float)*(uint8_t *)it.ptr;
    case K_B:   return *(bool *)it.ptr ? 1.0f : 0.0f;
  }
  return 0;
}

void fixSpeeds() {
  if (cfg.minSpd > cfg.base) cfg.minSpd = cfg.base;
  if (cfg.maxSpd < cfg.base) cfg.maxSpd = cfg.base;
  if (cfg.tbExit < cfg.tbErr + 100) cfg.tbExit = cfg.tbErr + 100;
  if (cfg.minStart < cfg.baseEnd + 5) cfg.minStart = cfg.baseEnd + 5;
  for (uint8_t i = 0; i < 3; i++) {
    Preset &p = cfg.pre[i];
    if (p.minS > p.baseS) p.minS = p.baseS;
    if (p.maxS < p.baseS) p.maxS = p.baseS;
  }
}

void setVal(const Item &it, float v) {
  if (v != v) v = it.lo;                 // NaN safety
  if (v < it.lo) v = it.lo;
  if (v > it.hi) v = it.hi;
  switch (it.kind) {
    case K_F:   if (it.step > 0) v = roundf(v / it.step) * it.step;
                *(float *)it.ptr = v; break;
    case K_I:   *(int *)it.ptr = (int)lroundf(v); break;
    case K_U16: *(uint16_t *)it.ptr = (uint16_t)lroundf(v); break;
    case K_U8:  *(uint8_t *)it.ptr = (uint8_t)lroundf(v); break;
    case K_B:   *(bool *)it.ptr = (v >= 0.5f); break;
  }
}

void stepItem(const Item &it, int dir) {
  if (!isValue(it)) return;
  float v = getVal(it);
  if (it.labels) {                       // choices wrap around
    v += (dir > 0) ? 1 : -1;
    if (v > it.hi) v = it.lo;
    if (v < it.lo) v = it.hi;
  } else {
    v += dir * it.step;
  }
  setVal(it, v);
  fixSpeeds();
}

void printVal(const Item &it) {
  if (it.kind == K_SUB) { oled.print(">>"); return; }
  if (it.kind == K_ACT) {
    if (it.id == ACT_CAL) oled.print(calibrated ? "DONE" : "NEEDED");
    return;
  }
  float v = getVal(it);
  if (it.labels) { oled.print(it.labels[(int)v]); return; }
  if (it.kind == K_F) oled.print(v, it.dec);
  else                oled.print((long)lroundf(v));
  oled.print(it.unit);
}

// ---------------- Safe SAVE ----------------
// The flash write stalls the CPU: afterwards the OLED is re-initialised and the buttons re-synced.
void recoverDisplay() {
  oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  btnRecover();                                 // flash write can leave pins odd — restore keys
}

// ---------------- Save preview (what is being saved) ----------------
// UP / DOWN = scroll, OK = save, LEFT = cancel.
float getValFrom(const Item &it, const Settings &base) {
  const uint8_t *p = (const uint8_t *)&base + ((const uint8_t *)it.ptr - (const uint8_t *)&cfg);
  switch (it.kind) {
    case K_F:   return *(const float *)p;
    case K_I:   return (float)*(const int *)p;
    case K_U16: return (float)*(const uint16_t *)p;
    case K_U8:  return (float)*(const uint8_t *)p;
    case K_B:   return *(const bool *)p ? 1.0f : 0.0f;
  }
  return 0;
}

void fmtVal(const Item &it, float v, char *out, size_t n) {
  if (it.labels) {
    int k = (int)lroundf(v);
    if (k < 0) k = 0;
    if (k > (int)it.hi) k = (int)it.hi;
    snprintf(out, n, "%s", it.labels[k]);
    return;
  }
  if (it.kind == K_F) {
    int p = 1;
    for (uint8_t d = 0; d < it.dec; d++) p *= 10;
    long iv = lroundf(fabsf(v) * p);
    long fr = iv % p;
    char frac[8];
    for (int d = it.dec - 1; d >= 0; d--) { frac[d] = (char)('0' + (fr % 10)); fr /= 10; }
    frac[it.dec] = 0;
    snprintf(out, n, "%s%ld.%s", (v < 0) ? "-" : "", iv / p, frac);
    return;
  }
  snprintf(out, n, "%ld", (long)lroundf(v));
}

struct Change { uint8_t m; uint8_t i; };
const int MAX_CHANGES = 96;
Change chg[MAX_CHANGES];
int nChg = 0;

// only items that live inside cfg are saved (Race mode / Start spd / Brake dist are RAM-only,
// they are in their own group so they must be skipped here)
static bool itemInCfg(const Item &it) {
  const uint8_t *p = (const uint8_t *)it.ptr;
  return p >= (const uint8_t *)&cfg && p < (const uint8_t *)&cfg + sizeof(Settings);
}

void buildChanges() {
  nChg = 0;
  for (uint8_t m = 1; m < MENU_COUNT; m++) {
    if (m == G_QUICK) continue;                       // quick menu only repeats items that are listed elsewhere
    for (uint8_t i = 0; i < menus[m].count; i++) {
      const Item &it = menus[m].items[i];
      if (!isValue(it)) continue;
      if (!itemInCfg(it)) continue;
      if (fabsf(getVal(it) - getValFrom(it, savedCfg)) > 0.0005f && nChg < MAX_CHANGES) {
        chg[nChg].m = m;
        chg[nChg].i = i;
        nChg++;
      }
    }
  }
}

// ---- "not saved yet" markers for the menu (dot at the left edge of a row) ----
static bool itemChanged(const Item &it) {
  if (!isValue(it) || !itemInCfg(it)) return false;
  return fabsf(getVal(it) - getValFrom(it, savedCfg)) > 0.0005f;
}

// true if anything inside this group (also sub-groups) differs from the saved data
bool groupChanged(uint8_t g) {
  const Menu &mn = menus[g];
  for (uint8_t i = 0; i < mn.count; i++) {
    const Item &it = mn.items[i];
    if (it.kind == K_SUB) { if (groupChanged(it.id)) return true; }
    else if (itemChanged(it)) return true;
  }
  return false;
}

bool anyChanged() { return calDirty || groupChanged(G_MAIN); }

// true = user pressed OK (save), false = cancelled
bool confirmSave() {
  buildChanges();
  const int total = nChg + (calDirty ? 1 : 0);
  const int rows = 5;
  int maxTop = (total > rows) ? total - rows : 0;
  int top = 0;
  bool redraw = true;

  waitRelease(BTN_OK);
  resyncButtons();
  while (true) {
    scanButtons();
    if (ev[B_OK])   break;
    if (ev[B_LEFT]) { waitRelease(BTN_LEFT); resyncButtons(); return false; }
    if (ev[B_DOWN] && top < maxTop) { top++; redraw = true; }
    if (ev[B_UP]   && top > 0)      { top--; redraw = true; }

    if (redraw) {
      redraw = false;
      oled.clearDisplay();
      oled.setTextColor(SSD1306_WHITE);
      oled.setTextSize(1);
      oled.setCursor(0, 0);
      if (total == 0) {
        oled.print("Save");
        oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
        if (memcmp(cfg.pre, savedCfg.pre, sizeof(cfg.pre)) != 0) {
          oled.setCursor(0, 20); oled.print("Presets Changed.");
          oled.setCursor(0, 32); oled.print("Ok = Save Them");
        } else {
          oled.setCursor(0, 20); oled.print("No New Changes.");
          oled.setCursor(0, 32); oled.print("Same As Saved Data.");
        }
      } else {
        char hb[24];
        snprintf(hb, sizeof(hb), "Saving %d New", total);
        oled.print(hb);
        oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);

        for (int r = 0; r < rows && top + r < total; r++) {
          int e = top + r;
          int y = 11 + r * 9;
          char nm[24], val[24];
          if (calDirty && e == 0) {
            snprintf(nm, sizeof(nm), "Calibration");
            snprintf(val, sizeof(val), "NEW");
          } else {
            const Change &c = chg[e - (calDirty ? 1 : 0)];
            const Item &it = menus[c.m].items[c.i];
            char ov[12], nv[12];
            fmtVal(it, getValFrom(it, savedCfg), ov, sizeof(ov));
            fmtVal(it, getVal(it), nv, sizeof(nv));
            snprintf(nm, sizeof(nm), "%s", it.name);
            snprintf(val, sizeof(val), "%s>%s", ov, nv);
          }
          int vlen = (int)strlen(val);
          int maxName = (120 - 6 * vlen) / 6 - 1;
          if (maxName < 3) maxName = 3;
          if ((int)strlen(nm) > maxName) nm[maxName] = 0;
          oled.setCursor(0, y);                 oled.print(nm);
          oled.setCursor(120 - 6 * vlen, y);    oled.print(val);
        }
        if (total > rows) {
          int th = 45 * rows / total;
          int ty = 11 + (45 - th) * top / maxTop;
          oled.fillRect(126, ty, 2, th, SSD1306_WHITE);
        }
      }
      oled.setCursor(0, 56);
      oled.print(total > rows ? "^v Scroll Ok=save <" : "Ok=save   <=cancel");
      oled.display();
    }
    delay(1);
  }
  waitRelease(BTN_OK);
  resyncButtons();
  return true;
}

void saveWithNotice() {
  if (!confirmSave()) {
    message("Save Cancelled", "", 800);
    resyncButtons();
    return;
  }
  message("Saving...", "Please Wait", 0);
  bool ok = saveAll();
  recoverDisplay();
  if (ok) { savedCfg = cfg; calDirty = false; }
  if (ok) message("Customize Data", "Is Saved!", 1500);
  else    message(USE_FLASH_SAVE ? "Save Failed" : "Save Disabled", saveErr, 2500);
  waitRelease(BTN_OK);
  resyncButtons();
}

// ---------------- Big edit screen for one number ----------------
void editValue(const Item &it) {
  waitRelease(BTN_OK);
  resyncButtons();
  bool redraw = true;
  while (true) {
    scanButtons();
    if (ev[B_LEFT])  { stepItem(it, -1);  redraw = true; }
    if (ev[B_RIGHT]) { stepItem(it, +1);  redraw = true; }
    if (ev[B_DOWN])  { stepItem(it, -10); redraw = true; }
    if (ev[B_UP])    { stepItem(it, +10); redraw = true; }
    if (ev[B_OK]) break;

    if (redraw) {
      redraw = false;
      oled.clearDisplay();
      oled.setTextColor(SSD1306_WHITE);
      oled.setTextSize(1);
      oled.setCursor(0, 0);  oled.print(it.name);
      oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
      oled.setTextSize(2);
      oled.setCursor(0, 18); printVal(it);
      oled.setTextSize(1);
      oled.setCursor(0, 40);
      oled.print("range ");
      if (it.kind == K_F) { oled.print(it.lo, it.dec); oled.print(".."); oled.print(it.hi, it.dec); }
      else                { oled.print((long)it.lo);   oled.print(".."); oled.print((long)it.hi); }
      oled.setCursor(0, 56); oled.print("</>:1 ^v:10 Ok=done");
      oled.display();
    }
    delay(1);
  }
  waitRelease(BTN_OK);
  btnRecover();
}

// ---------------- Button test (Tools > Button test) ----------------
// Shows, for every button, the RAW pin level (box filled = pin reads LOW = pressed) and how many
// press events the menu code produced. Hold OK for 1 s to leave.
//   box fills but count does not rise -> code problem
//   box never fills when pressed      -> pin / switch / wiring problem (electrical)
void buttonTest() {
  btnRecover();
  waitRelease(BTN_OK);
  uint16_t cnt[5] = {0, 0, 0, 0, 0};
  const char *nm[5] = {"UP", "LT", "OK", "RT", "DN"};
  uint32_t okHold = 0, lastDraw = 0;
  uint16_t leftLowTotal = 0;                 // times the LEFT pin was seen LOW (any sample)
  while (true) {
    scanButtons();
    for (uint8_t i = 0; i < 5; i++) if (ev[i]) cnt[i]++;

    if (!digitalRead(BTN_OK)) {
      if (okHold == 0) okHold = millis();
      if (millis() - okHold > 1000) break;
    } else okHold = 0;

    uint8_t lows = 0;                        // LEFT raw samples
    for (uint8_t k = 0; k < 8; k++) { if (!digitalRead(BTN_LEFT)) lows++; delayMicroseconds(20); }
    if (lows) leftLowTotal++;

    if (millis() - lastDraw > 50) {
      lastDraw = millis();
      oled.clearDisplay();
      oled.setTextSize(1);
      oled.setTextColor(SSD1306_WHITE);
      oled.setCursor(0, 0); oled.print("Button Test");
      for (uint8_t i = 0; i < 5; i++) {
        int x = i * 25 + 2;
        oled.setCursor(x, 12); oled.print(nm[i]);
        bool low = !digitalRead(btnPins[i]);
        if (low) oled.fillRect(x, 22, 18, 10, SSD1306_WHITE);
        else     oled.drawRect(x, 22, 18, 10, SSD1306_WHITE);
        oled.setCursor(x, 36); oled.print(cnt[i]);
      }
      char b[24];
      snprintf(b, sizeof(b), "LT raw %u/8 seen %u", lows, leftLowTotal);
      oled.setCursor(0, 48); oled.print(b);
      oled.setCursor(0, 57); oled.print("Hold Ok 1s = Exit");
      oled.display();
    }
    delay(2);
  }
  waitRelease(BTN_OK);
  resyncButtons();
}

// ---------------- Motor test (Tools / Settings > Motor) ----------------
void motorTest() {
  waitRelease(BTN_OK);
  message("Motor Test", "Lift The Robot!", 0);
  oled.setCursor(0, 40); oled.print("Ok=start Other=back"); oled.display();
  resyncButtons();
  while (true) {
    scanButtons();
    if (ev[B_OK]) break;
    if (ev[B_UP] || ev[B_LEFT] || ev[B_RIGHT] || ev[B_DOWN]) { resyncButtons(); return; }
    delay(1);
  }
  waitRelease(BTN_OK);

  const char *stepName[4] = {"Left Wheel Fwd", "Right Wheel Fwd", "Both Fwd", "Both Back"};
  const int spd[4][2] = {{120, 0}, {0, 120}, {120, 120}, {-120, -120}};
  digitalWrite(STBY, HIGH);
  for (uint8_t k = 0; k < 4; k++) {
    message("Motor Test", stepName[k], 0);
    oled.setCursor(0, 40); oled.print("Ok = Stop"); oled.display();
    drive(spd[k][0], spd[k][1]);
    bool stop = false;
    uint32_t t0 = millis();
    while (millis() - t0 < 900) {
      if (!digitalRead(BTN_OK)) { stop = true; break; }
      delay(5);
    }
    drive(0, 0);
    delay(250);
    if (stop) break;
  }
  brakeMotors();
  waitRelease(BTN_OK);
  message("Wrong Direction?", "Settings > Motor", 1500);
  resyncButtons();
}

// ---------------- Reset / undo (Settings > Reset) ----------------
// Invert / Reverse / Motor dir / battery wiring belong to the hardware and are always kept.
void resetValues() {
  waitRelease(BTN_OK);
  if (!askYes("Reset All Values?", "Calibration Kept")) return;
  bool inv = cfg.invert, rev = cfg.reverse;
  uint8_t fa = cfg.flipA, fb = cfg.flipB;
  uint8_t bc = cfg.batCells; float br = cfg.batRatio;
  cfg = Settings();
  cfg.invert = inv; cfg.reverse = rev; cfg.flipA = fa; cfg.flipB = fb;
  cfg.batCells = bc; cfg.batRatio = br;
  message("Defaults Loaded", "Save To Keep Them", 1300);
  resyncButtons();
}

// back to the values of the LAST SAVE (RAM only; flash is not touched)
void undoChanges() {
  waitRelease(BTN_OK);
  if (!askYes("Undo All Changes?", "Back To Last Save")) return;
  bool inv = cfg.invert, rev = cfg.reverse;
  uint8_t fa = cfg.flipA, fb = cfg.flipB;
  cfg = savedCfg;
  cfg.invert = inv; cfg.reverse = rev; cfg.flipA = fa; cfg.flipB = fb;
  message("Restored", "Last Saved Values", 1300);
  resyncButtons();
}

// SAFE / NORMAL / FAST back to the factory values (RAM only until SAVE)
void resetPresets() {
  waitRelease(BTN_OK);
  if (!askYes("Reset Presets?", "Safe Normal Fast")) return;
  Settings d;
  for (uint8_t i = 0; i < 3; i++) cfg.pre[i] = d.pre[i];
  message("Presets Reset", "Save To Keep Them", 1300);
  resyncButtons();
}

// ---------------- Battery info screen (Tools > Battery info) ----------------
void batteryScreen() {
  waitRelease(BTN_OK);
  resyncButtons();
  uint32_t last = 0;
  bool redraw = true;
  while (true) {
    scanButtons();
    if (ev[B_OK]) break;
    if (ev[B_UP])    { cfg.batRatio = constrain(cfg.batRatio + 0.05f, 1.0f, 10.0f); redraw = true; }
    if (ev[B_DOWN])  { cfg.batRatio = constrain(cfg.batRatio - 0.05f, 1.0f, 10.0f); redraw = true; }
    if (ev[B_RIGHT]) { cfg.batRatio = constrain(cfg.batRatio + 0.01f, 1.0f, 10.0f); redraw = true; }
    if (ev[B_LEFT])  { cfg.batRatio = constrain(cfg.batRatio - 0.01f, 1.0f, 10.0f); redraw = true; }

    if (redraw || millis() - last > 300) {
      last = millis();
      redraw = false;
      bool wasOn = cfg.batOn;
      cfg.batOn = 1;                         // show the reading even if the monitor is OFF
      updateBattery(true);
      cfg.batOn = wasOn;
      char vb[16];
      fmtBatV(vb, sizeof(vb));
      oled.clearDisplay();
      oled.setTextColor(SSD1306_WHITE);
      oled.setTextSize(1);
      oled.setCursor(0, 0);  oled.print("Battery");
      oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
      oled.setTextSize(2);
      oled.setCursor(0, 14);
      if (batValid) { oled.print(vb); oled.print(" "); oled.print(batPct); oled.print("%"); }
      else          oled.print("No Bat");
      oled.setTextSize(1);
      oled.setCursor(0, 34);
      if (batValid) { oled.print(cfg.batCells); oled.print("S Li-ion estimate"); }
      else          { oled.print("pin reads "); oled.print(vb); oled.print(" (check PB1)"); }
      oled.setCursor(0, 44); oled.print("Ratio "); oled.print(cfg.batRatio, 2);
      oled.setCursor(0, 56); oled.print("^v:.05 <>:.01 Ok=back");
      oled.display();
    }
    delay(5);
  }
  waitRelease(BTN_OK);
  resyncButtons();
}

// ---------------- Lap stats screen (Tools > Lap stats) ----------------
void lapScreen() {
  waitRelease(BTN_OK);
  resyncButtons();
  bool redraw = true;
  while (true) {
    scanButtons();
    if (ev[B_OK] || ev[B_LEFT]) break;           // OK or LEFT = back
    if (ev[B_UP]) { lapCount = 0; lastLapMs = 0; prevLapMs = 0; bestLapMs = 0; redraw = true; }
    if (redraw) {
      redraw = false;
      char b[16];
      oled.clearDisplay();
      oled.setTextColor(SSD1306_WHITE);
      oled.setTextSize(1);
      oled.setCursor(0, 0);  oled.print("Lap Stats");
      oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
      oled.setCursor(0, 14); oled.print("Laps done: "); oled.print(lapCount);
      if (lapCount == 0) {
        oled.setCursor(0, 28); oled.print("No Finished Lap Yet");
      } else {
        fmtTime(lastLapMs, b, sizeof(b));
        oled.setCursor(0, 26); oled.print("Last "); oled.print(b);
        fmtTime(bestLapMs, b, sizeof(b));
        oled.setCursor(0, 38); oled.print("Best "); oled.print(b);
      }
      oled.setCursor(0, 56); oled.print("Up=reset  Ok/< Back");
      oled.display();
    }
    delay(5);
  }
  waitRelease(BTN_OK);
  waitRelease(BTN_LEFT);
  resyncButtons();
}

// ---------------- Run report screen (Tools > Run report) ----------------
void reportScreen() {
  waitRelease(BTN_OK);
  char b[28], t[16];
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);  oled.print("Run Report");
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
  if (!rs.valid) {
    oled.setCursor(0, 24); oled.print("No Run Yet");
  } else {
    const char *why[3] = {"STOPPED", "FINISH", "LOST"};
    fmtTime(rs.timeMs, t, sizeof(t));
    // W = anti-wobble triggers, L = loops passed
    snprintf(b, sizeof(b), "%s %s W%u L%u", t, why[rs.endReason],
             (unsigned)(rs.awHits > 9 ? 9 : rs.awHits), (unsigned)(rs.loopsDone > 9 ? 9 : rs.loopsDone));
    oled.setCursor(0, 12); oled.print(b);
    snprintf(b, sizeof(b), "Gap %u/%uok Corn %u", rs.gaps, rs.gapsOk, rs.corners);
    oled.setCursor(0, 21); oled.print(b);
    snprintf(b, sizeof(b), "Uturn %u Turn %u WZ %u", rs.uturns, rs.turns, rs.wzones);
    oled.setCursor(0, 30); oled.print(b);
    unsigned tbPct = rs.timeMs ? (unsigned)((uint64_t)rs.turboMs * 100 / rs.timeMs) : 0;
    snprintf(b, sizeof(b), "MaxE %d Tb %u%% x%u", (int)rs.maxErr, tbPct, (unsigned)rs.turboExits);
    oled.setCursor(0, 39); oled.print(b);
    unsigned long avg = rs.loops ? (unsigned long)(rs.sumUs / rs.loops) : 0;
    snprintf(b, sizeof(b), "Loop %lu/%lu ov%lu", avg, (unsigned long)rs.maxUs, (unsigned long)rs.overruns);
    oled.setCursor(0, 48); oled.print(b);
  }
  oled.setCursor(0, 57); oled.print("Ok / < = Back");
  oled.display();
  waitExitKey();                                 // OK or LEFT = back
}

// ---------------- Run graph screen (Tools > Run graph) ----------------
// error trace (up = line on the right). Bottom marks: turbo / lock reject / line lost
void graphScreen() {
  waitRelease(BTN_OK);
  resyncButtons();
  int maxOff = (logCount > 128) ? logCount - 128 : 0;
  int off = 0;
  bool redraw = true;
  while (true) {
    scanButtons();
    if (ev[B_OK]) break;
    if (ev[B_RIGHT]) { off += 32;  redraw = true; }
    if (ev[B_LEFT])  { off -= 32;  redraw = true; }
    if (ev[B_UP])    { off += 128; redraw = true; }
    if (ev[B_DOWN])  { off -= 128; redraw = true; }
    off = constrain(off, 0, maxOff);

    if (redraw) {
      redraw = false;
      oled.clearDisplay();
      oled.setTextColor(SSD1306_WHITE);
      oled.setTextSize(1);
      oled.setCursor(0, 0);
      if (logCount == 0) oled.print("No Run Data  Ok=back");
      else {
        oled.print("t~");
        oled.print((logTotal - logCount + off) * LOG_EVERY * (LOOP_US / 1000000.0f), 1);
        oled.print("s  <> OK");
        for (uint8_t x = 0; x < 128; x += 4) oled.drawPixel(x, 31, SSD1306_WHITE);
        for (int x = 0; x < 128 && off + x < logCount; x++) {
          int i = (logHead + LOG_N - logCount + off + x) % LOG_N;
          oled.drawPixel(x, 31 - logErr[i] * 21 / 125, SSD1306_WHITE);
          if (logFlg[i] & 4) oled.drawFastVLine(x, 54, 2, SSD1306_WHITE);
          if (logFlg[i] & 2) oled.drawFastVLine(x, 58, 2, SSD1306_WHITE);
          if (logFlg[i] & 1) oled.drawFastVLine(x, 62, 2, SSD1306_WHITE);
        }
      }
      oled.display();
    }
    delay(5);
  }
  waitRelease(BTN_OK);
  resyncButtons();
}

// ---------------- Presets ----------------
const char *const preNames[3] = {"SAFE", "NORMAL", "FAST"};

void loadPreset(uint8_t i) {                 // use now (RAM). SAVE keeps it after power off.
  const Preset &p = cfg.pre[i];
  cfg.maxSpd = p.maxS; cfg.base = p.baseS; cfg.minSpd = p.minS;
  cfg.kp = p.kp; cfg.kd = p.kd; cfg.kpT = p.kpT; cfg.kdT = p.kdT;
  fixSpeeds();
  waitRelease(BTN_OK);
  message("Preset Loaded:", preNames[i], 900);
  message("Ready - Press Run", "Save = Keep It", 900);
}

// ESP32 v3 driving feel: no turbo, same PID, speed falls evenly with the curve
void fillSmooth(Settings &c) {
  c.tbOn = 0;
  c.kp = 0.030f; c.ki = 0.000f; c.kd = 0.45f;
  c.base = 160; c.minSpd = 120; c.maxSpd = 255;
  c.deadband = 300; c.errF = 0.30f; c.dF = 0.20f; c.rawErrLim = 2000;
  c.accel = 6; c.decel = 15; c.slew = 25;
  c.sharpErr = 2900; c.sharpOut = 170; c.sharpIn = -80;
  c.baseEnd = 5; c.minStart = 100;
}

// shows the values first; OK on APPLY loads them (RAM until SAVE), LEFT = back
void loadSmooth() {
  Settings v = cfg;
  fillSmooth(v);
  waitRelease(BTN_OK);
  resyncButtons();

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);   oled.print("Smooth   Turbo Off");
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
  oled.setCursor(0, 13);  oled.print("Kp "); oled.print(v.kp, 3);
  oled.setCursor(0, 23);  oled.print("Ki "); oled.print(v.ki, 3);
  oled.setCursor(0, 33);  oled.print("Kd "); oled.print(v.kd, 2);
  oled.setCursor(68, 13); oled.print("Base "); oled.print(v.base);
  oled.setCursor(68, 23); oled.print("Max  "); oled.print(v.maxSpd);
  oled.setCursor(68, 33); oled.print("Min  "); oled.print(v.minSpd);
  oled.fillRect(0, 50, 44, 13, SSD1306_WHITE);        // APPLY button
  oled.setTextColor(SSD1306_BLACK);
  oled.setCursor(7, 53);  oled.print("Apply");
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(50, 53); oled.print("Ok   <=back");
  oled.display();

  while (true) {
    scanButtons();
    if (ev[B_OK]) break;
    if (ev[B_LEFT]) { waitRelease(BTN_LEFT); resyncButtons(); return; }
    delay(1);
  }
  waitRelease(BTN_OK);
  fillSmooth(cfg);
  fixSpeeds();
  message("Preset applied:", "Smooth", 900);
  message("Ready - Press Run", "Save = Keep It", 900);
  resyncButtons();
}

void storePreset(uint8_t i) {                // remember the current values in this slot
  Preset &p = cfg.pre[i];
  p.maxS = cfg.maxSpd; p.baseS = cfg.base; p.minS = cfg.minSpd;
  p.kp = cfg.kp; p.kd = cfg.kd; p.kpT = cfg.kpT; p.kdT = cfg.kdT;
  waitRelease(BTN_OK);
  message("Preset Stored:", preNames[i], 900);
  message("Press Save To", "Write It To Flash", 900);
}

// ---------------- Navigation ----------------
// Every group remembers which group opened it and which row was selected there,
// so "back" returns to the right place at any depth (Drive > Presets > Edit SAFE > ...).
void enterGroup(uint8_t g) {
  parentMenu[g] = (uint8_t)curMenu;
  parentSel[g]  = sel;
  curMenu = g;
  sel = 1;                               // row 0 = "< Back"
  menuTop = 0;
}

void goBack() {
  if (curMenu == G_MAIN) {               // main menu -> HOME screen
    onHome = true;
    return;
  }
  if (curMenu == G_QUICK) {              // quick menu was opened from HOME -> back to HOME
    curMenu = G_MAIN;
    sel = 0;
    menuTop = 0;
    onHome = true;
    return;
  }
  uint8_t p = parentMenu[curMenu];
  sel = parentSel[curMenu];
  curMenu = p;
  menuTop = 0;
}

void doAction(uint8_t id) {
  switch (id) {
    case ACT_RUN:
      if (!calibrated) { if (calibrateAndConfirm()) runRobot(); }   // first time: calibrate
      else runRobot();                                              // already calibrated: run directly
      break;
    case ACT_CAL:   calibrateOnly();  break;
    case ACT_CALRST: resetCalibration(); break;
    case ACT_VIEW:  viewSensors();    break;
    case ACT_SAVE:  saveWithNotice(); break;
    case ACT_BACK:  waitRelease(BTN_OK); goBack(); break;
    case ACT_MTEST: motorTest();      break;
    case ACT_BTEST: buttonTest();     break;
    case ACT_RESET: resetValues();    break;
    case ACT_UNDO:  undoChanges();    break;
    case ACT_PRESETRST: resetPresets(); break;
    case ACT_BAT:   batteryScreen();  break;
    case ACT_LAPS:  lapScreen();      break;
    case ACT_REPORT: reportScreen();  break;
    case ACT_GRAPH: graphScreen();    break;
    case ACT_SMOOTH: loadSmooth();    break;
    case ACT_LOAD0: case ACT_LOAD1: case ACT_LOAD2:    loadPreset(id - ACT_LOAD0);   break;
    case ACT_STORE0: case ACT_STORE1: case ACT_STORE2: storePreset(id - ACT_STORE0); break;
  }
  btnRecover();                                   // every action leaves keys clean
}

// value of a row as text (for the right-aligned column of the menu)
static void valStr(const Item &it, char *out, size_t n) {
  out[0] = 0;
  if (it.kind == K_SUB) { snprintf(out, n, ">>"); return; }
  if (it.kind == K_ACT) {
    if (it.id == ACT_CAL) snprintf(out, n, "%s", calibrated ? "DONE" : "NEEDED");
    return;
  }
  char t[16];
  fmtVal(it, getVal(it), t, sizeof(t));
  snprintf(out, n, "%s%s", t, it.unit);
}

void drawMenu() {
  const uint8_t rows = 6;
  const Menu &mn = menus[curMenu];

  if (sel < menuTop)         menuTop = sel;
  if (sel >= menuTop + rows) menuTop = sel - rows + 1;
  int maxTop = (mn.count > rows) ? mn.count - rows : 0;
  menuTop = constrain(menuTop, 0, maxTop);

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);

  // title = where you are ("Drive > Turbo"), position "3/7" on the right
  char pos[8];
  pos[0] = 0;
  if (curMenu != G_MAIN) snprintf(pos, sizeof(pos), "%d/%d", sel + 1, mn.count);
  int avail = 21 - (int)strlen(pos) - (pos[0] ? 1 : 0);
  char title[32];
  snprintf(title, sizeof(title), "%s", mn.title);
  if (curMenu != G_MAIN && curMenu != G_QUICK) {
    uint8_t p = parentMenu[curMenu];
    if (p != G_MAIN) {
      char t2[32];
      snprintf(t2, sizeof(t2), "%s > %s", menus[p].title, mn.title);
      if ((int)strlen(t2) <= avail) snprintf(title, sizeof(title), "%s", t2);
    }
  }
  if ((int)strlen(title) > avail) title[avail] = 0;
  oled.setCursor(0, 0);
  oled.print(title);
  if (pos[0]) {
    oled.setCursor(128 - 6 * strlen(pos), 0);
    oled.print(pos);
  }
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);

  for (uint8_t r = 0; r < rows && menuTop + r < mn.count; r++) {
    uint8_t idx = menuTop + r;
    const Item &it = mn.items[idx];
    int y = 11 + r * 9;
    if (idx == sel) {                    // selected row = inverted bar
      oled.fillRect(0, y - 1, 124, 9, SSD1306_WHITE);
      oled.setTextColor(SSD1306_BLACK);
    } else {
      oled.setTextColor(SSD1306_WHITE);
    }

    bool changed = false;                // "not saved yet" dot at the left edge
    if (it.kind == K_SUB)                changed = groupChanged(it.id);
    else if (it.kind == K_ACT)           changed = (it.id == ACT_SAVE) && anyChanged();
    else                                 changed = itemChanged(it);
    if (changed) oled.fillRect(0, y + 2, 2, 4, (idx == sel) ? SSD1306_BLACK : SSD1306_WHITE);

    char vs[16];                         // value text, right-aligned, so long full names fit
    valStr(it, vs, sizeof(vs));
    int vlen = (int)strlen(vs);
    int maxName = (123 - 3 - 6 * vlen) / 6;
    char nm[24];
    snprintf(nm, sizeof(nm), "%s", it.name);
    if (maxName < 1) maxName = 1;
    if ((int)strlen(nm) > maxName) nm[maxName] = 0;
    oled.setCursor(3, y);             oled.print(nm);
    oled.setCursor(123 - 6 * vlen, y); oled.print(vs);
  }
  oled.setTextColor(SSD1306_WHITE);

  if (mn.count > rows) {                 // scroll bar
    int th = 53 * rows / mn.count;
    int ty = 11 + (53 - th) * menuTop / maxTop;
    oled.fillRect(126, ty, 2, th, SSD1306_WHITE);
  }
  oled.display();
}

// ---------------- HOME screen: everything to check before a run, at a glance ----------------
//  Same look as the menu. UP / DOWN = scroll (nothing can be changed here).
//  The LAST row "Main Menu = Ok" is the way out. OK / RIGHT = main menu, LEFT = quick menu.
//  "*" after the title = something is not saved yet
const uint8_t HOME_ROWS = 7;          // 6 status rows + "Main Menu = Ok"
uint8_t homeSel = 0;                  // cursor (white bar)
uint8_t homeTop = 0;

void drawHome() {
  const uint8_t rows = 6;
  char b[24];

  if (homeSel < homeTop)         homeTop = homeSel;
  if (homeSel >= homeTop + rows) homeTop = homeSel - rows + 1;
  uint8_t maxTop = HOME_ROWS - rows;
  if (homeTop > maxTop) homeTop = maxTop;

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);

  oled.setCursor(0, 0);
  oled.print(anyChanged() ? "Venom LFR *" : "Venom LFR");
  if (cfg.batOn && batValid) {
    char v[12];
    fmtBatV(v, sizeof(v));
    snprintf(b, sizeof(b), "%s %d%%", v, batPct);
  } else {
    snprintf(b, sizeof(b), "No Battery");
  }
  oled.setCursor(128 - 6 * strlen(b), 0);
  oled.print(b);
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);

  const char *lab[HOME_ROWS] = {"Calibration", "Priority", "T Junction", "White Zone", "Turbo", "Base Speed", "Main Menu = OK"};
  char val[HOME_ROWS][12];
  snprintf(val[0], sizeof(val[0]), "%s", calibrated ? "OK" : "NEEDED");
  snprintf(val[1], sizeof(val[1]), "%s", prioNames[cfg.priority > 2 ? 0 : cfg.priority]);
  snprintf(val[2], sizeof(val[2]), "%s", jNames[cfg.jmode > 1 ? 0 : cfg.jmode]);
  snprintf(val[3], sizeof(val[3]), "%s", cfg.invOn ? "ON" : "OFF");
  snprintf(val[4], sizeof(val[4]), "%s", cfg.tbOn ? "ON" : "OFF");
  snprintf(val[5], sizeof(val[5]), "%d", cfg.base);
  val[6][0] = 0;
  for (uint8_t r = 0; r < rows; r++) {
    uint8_t idx = homeTop + r;
    int y = 11 + r * 9;
    if (idx == homeSel) {                            // cursor row = white bar, black text
      oled.fillRect(0, y - 1, 124, 9, SSD1306_WHITE);
      oled.setTextColor(SSD1306_BLACK);
    } else {
      oled.setTextColor(SSD1306_WHITE);
    }
    oled.setCursor(3, y);                         oled.print(lab[idx]);
    oled.setCursor(123 - 6 * strlen(val[idx]), y); oled.print(val[idx]);
  }
  oled.setTextColor(SSD1306_WHITE);

  int th = 53 * rows / HOME_ROWS;                    // scroll bar
  int ty = 11 + (53 - th) * homeTop / maxTop;
  oled.fillRect(126, ty, 2, th, SSD1306_WHITE);
  oled.display();
}

// start-up splash: white screen, black text
void bootMessage(const char *l1, const char *l2, uint16_t ms) {
  oled.clearDisplay();
  oled.fillRect(0, 0, 128, 64, SSD1306_WHITE);
  oled.setTextColor(SSD1306_BLACK);
  oled.setTextSize(2);
  oled.setCursor(10, 14); oled.print(l1);
  oled.setTextSize(1);
  oled.setCursor(10, 42); oled.print(l2);
  oled.display();
  oled.setTextColor(SSD1306_WHITE);
  delay(ms);
}

// ---------------- Setup / loop ----------------
void setup() {
  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, LOW);
#if USE_PWM_FREQ
  analogWriteFrequency(20000);                          // delete this line if it errors (or set USE_PWM_FREQ 0)
#endif
  analogWrite(PWMA, 0); analogWrite(PWMB, 0);

  buttonsAsInputs();                              // INPUT_PULLUP on all 5 keys

  pinMode(MUX_S0, OUTPUT); pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT); pinMode(MUX_S3, OUTPUT);
  pinMode(MUX_SIG, INPUT_ANALOG);
  pinMode(BAT_PIN, INPUT_ANALOG);
  analogReadResolution(12);
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { minV[i] = 0; maxV[i] = 4095; }

  // sensor weights: -3500 .. +3500
  for (uint8_t i = 0; i < NUM_SENSORS; i++) weights[i] = ((float)i - (NUM_SENSORS - 1) / 2.0f) * STEP;

  Wire.setSDA(I2C_SDA);
  Wire.setSCL(I2C_SCL);
  Wire.begin();
  Wire.setClock(400000);
  oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);

  if (loadAll()) bootMessage("Venom LFR", "Settings Loaded", 1000);
  else           bootMessage("Venom LFR", "Calibration Needed", 1000);

  fixSpeeds();                                          // also covers the "nothing saved yet" case
  savedCfg = cfg;
  updateBattery(true);
  for (uint8_t i = 0; i < MENU_COUNT; i++) { parentMenu[i] = G_MAIN; parentSel[i] = 0; }
  curMenu = G_MAIN; sel = 0; menuTop = 0; onHome = true;   // start on the HOME screen
  btnRecover();                                         // pins + edge state after PWM/OLED init
}

void loop() {
  static bool dirty = true;
  static uint32_t lastBat = 0, lastHome = 0;
  scanButtons();

  if (cfg.batOn && millis() - lastBat > 1000) {
    lastBat = millis();
    updateBattery(false);
  }

  // ---- HOME screen ----
  if (onHome) {
    if (ev[B_OK]) {                                     // open the main menu
      waitRelease(BTN_OK);
      onHome = false; curMenu = G_MAIN; menuTop = 0;
      resyncButtons();
      dirty = true;
    } else if (ev[B_RIGHT]) {
      waitRelease(BTN_RIGHT);
      onHome = false; curMenu = G_MAIN; menuTop = 0;
      resyncButtons();
      dirty = true;
    } else if (ev[B_LEFT]) {                            // quick menu (moved from UP: UP / DOWN now scroll)
      waitRelease(BTN_LEFT);
      onHome = false; curMenu = G_QUICK; sel = 2; menuTop = 0;   // row 2 = Priority (not RUN)
      resyncButtons();
      dirty = true;
    } else if (ev[B_UP]) {                              // scroll up (view only)
      homeSel = (homeSel + HOME_ROWS - 1) % HOME_ROWS;
      dirty = true;
    } else if (ev[B_DOWN]) {                            // scroll down (view only)
      homeSel = (homeSel + 1) % HOME_ROWS;
      dirty = true;
    } else if (dirty || millis() - lastHome > 500) {
      lastHome = millis();
      drawHome();
      dirty = false;
    }
    delay(1);
    return;
  }

  const Menu &mn = menus[curMenu];
  const Item &it = mn.items[sel];

  if (ev[B_UP])        { sel = (sel + mn.count - 1) % mn.count; dirty = true; }
  else if (ev[B_DOWN]) { sel = (sel + 1) % mn.count;            dirty = true; }
  else if (ev[B_RIGHT]) {
    if (it.kind == K_SUB) enterGroup(it.id);          // open group
    else                  stepItem(it, +1);           // value +
    dirty = true;
  } else if (ev[B_LEFT]) {
    if (isValue(it)) stepItem(it, -1);                // value -
    else            goBack();                        // LEFT on an action row / group = back (main menu: HOME)
    dirty = true;
  } else if (ev[B_OK]) {
    if (it.kind == K_SUB)      { waitRelease(BTN_OK); enterGroup(it.id); resyncButtons(); }
    else if (it.kind == K_ACT) doAction(it.id);
    else if (it.labels)        stepItem(it, +1);      // ON/OFF, choices: next
    else                       editValue(it);         // number -> big edit screen
    dirty = true;
  }
  if (dirty) { if (!onHome) drawMenu(); dirty = !onHome ? false : true; }
  delay(1);
}
