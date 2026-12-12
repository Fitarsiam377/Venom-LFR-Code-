// =====================================================================
//  PID Line Follower v3 - STM32F401 Black Pill
//  (ESP32 v3 "stub / tick / triangle / crossing illusion rejection" ported)
//
//  Driver  : TB6612FNG        Sensor : 16ch analog MUX (SIG PA1, S0..S3 PA2..PA5)
//  Display : SSD1306 128x64 I2C (PB8 SCL, PB9 SDA)   Buttons: UP/LEFT/OK/RIGHT/DOWN
//
//  *** NEW v7 (PRESET EDITOR) ***
//   Menu "Presets" now has three sub-menus: SAFE >> / NORMAL >> / FAST >>.
//   Open one and you SEE and EDIT the 7 values stored in that slot:
//   Max / Base / Min speed, Kp, Kd, Turbo Kp, Turbo Kd.  (LEFT/RIGHT = 1 step,
//   OK = big edit screen).  "Load now" in the sub-menu uses the slot right away.
//   Edits are written to flash with the normal SAVE (the SAVE list shows them as
//   "SAFE Max 200>210" etc.).  The old Load / Store rows are still in "Presets".
//   Nothing else was changed.  Flash layout / SAVE_MAGIC are unchanged -> old saved
//   data still loads.
//
//  *** NEW (STRAIGHT = MAX SPEED, TURN = MIN SPEED) ***
//   - Straight line : if |smoothError| < STRAIGHT_ERR for STRAIGHT_MS (150 ms)
//                     both wheels get MAX speed directly (no PID correction).
//   - Turn / angle / Y-fork / corner / sharp turn : robot runs at MIN speed.
//   - MAX speed and MIN speed are set from the menu: Speed > Max speed / Min speed.
//   Only runPID() was changed (marked "TURBO" below). Everything else is unchanged.
//
//  *** NEW v6 (MENU: TURBO/LOCK + PRESETS + TURBO ON/OFF + REPORT) ***
//   1) Menu "Turbo/Lock": Turbo ON/OFF, Turbo err / time / exit, Base end / Min start (speed
//      levels), Lock jump / hold (Lock hold 0 = line lock OFF), Fork slew.  (all were fixed values)
//   2) Menu "Presets": Load / Store SAFE - NORMAL - FAST. A preset holds Max / Base / Min speed,
//      Kp, Kd, Turbo Kp, Turbo Kd. Load = use it now (RUN directly). Store = remember the current
//      values in that slot. SAVE writes presets to flash with everything else.
//   3) Run report: shows the % of the run spent in turbo and how many times turbo was left.
//   NOTE: Settings got new fields and SAVE_MAGIC was changed -> calibrate once and SAVE.
//
//  *** v5 (SMOOTH HIGH SPEED + LINE LOCK + SMOOTH PRIORITY) ***
//   - TURBO now keeps a gentle PD steering (menu: PID tuning > Turbo Kp / Turbo Kd), so the
//     robot does not drift or wobble at MAX speed. Hysteresis: turbo starts after 150 ms
//     straight and stops only when the error grows above TURBO_EXIT_ERR (no speed hunting).
//   - LINE LOCK: a sudden jump of the line position (another line / noise) is ignored for
//     LOCK_HOLD_MS, so the robot stays on the line it started on.
//   - PRIORITY: Y-fork pick is slew limited (no steering snap), the robot slows down at a
//     fork, and priority turns (branch / T-bar / T-end) are soft arcs instead of hard spins.
//   - 3 SPEED LEVELS: straight = MAX speed, light curve = BASE speed, sharp turn / Y-fork /
//     angle / corner = MIN speed (menu: Speed > Max speed / Base speed / Min speed).
//   NOTE: Settings got 2 new fields and SAVE_MAGIC was changed -> calibrate once and SAVE.
//
//  FIX (compile): enum LineState and struct SaveData are now defined BEFORE the
//                 first function (prioDir). The Arduino IDE auto-generates function
//                 prototypes at the first function, so types used in function
//                 signatures must be declared above it.
//
//  UNCHANGED vs STM32 v2 : all pins, 16ch MUX sensor, OLED menu, buttons,
//                          auto spin-calibration, auto polarity, find-line, flash save.
//  PORTED from ESP32 v3  : illusion (stub/tick/crossing) rejection, soft deadband,
//                          error/D/output filters, hardness (curve memory) speed control,
//                          sharp turn mode, GAP / CORNER / U-TURN recovery,
//                          finish-square stop, junction logic (disabled like ESP32),
//                          wheel slew limiting, 3 ms fixed loop.
//  Stopwatch on OLED, freezes when the line is lost (U-turn timeout).
//  Menu scrolls UP and DOWN. SAVE writes flash directly (HAL).
//  "Priority" menu item -> CENTER / LEFT / RIGHT at junctions.
//
//  UPDATE: Calibrate menu item now returns to menu after calibration
//          (does NOT auto-run). User can change values and then press RUN.
//
//  FIX (line-lost): "OK = menu" on the line-lost freeze screen now actually
//          returns to the menu. resyncButtons() is called after the wait so
//          the OK press is NOT seen as a fresh RUN press. Menu scrolls back
//          to the top. Calibration is kept; user can edit values and RUN.
//
//  FIX (compile): int menuTop moved above activate() so it compiles.
//
//  NEW (GAP LINE): dashed / broken line crossing.
//          When the line disappears the robot keeps going STRAIGHT for
//          GAP_MS at GAP_SPEED (wheels equal -> no steering, heading kept).
//          If the line comes back -> PID continues.
//          If NOT found within GAP_MS -> U-turn back to the old line.
//          Tune only GAP_MS (distance) and GAP_SPEED below.
//          Also: a lost line with a big error but WITHOUT any wide stub
//          is still treated as a gap if the robot was nearly straight
//          (GAP_STRAIGHT_ERR), so slightly off-center entry doesn't pivot.
//
//  NEW (GAP vs CORNER): decision also uses curve memory (hardness) read BEFORE
//          the line is lost: inside a curve + |error|>=CORNER_ERR -> CORNER, else GAP.
//  NEW (OLED): live stopwatch redraw only every RUN_DISPLAY_MS and only when calm
//          (OLED I2C redraw blocks the 3 ms loop ~20 ms).
//
//  NEW (SMOOTH): SUBSENSOR_INTERP - line position is an analog centroid between
//          sensors (not the digital blob centre) -> far less steering jitter.
//  FIX  (SAFE RUN): auto-invert at RUN keeps the flip only if it finds a real
//          narrow line (starting inside the black box no longer flips polarity).
//  NEW (SENSOR VIEW): shows the time of one sensor read in us (loop budget = 3000 us).
//
//  NEW (T / + JUNCTION): IGNORE_T_JUNCTION = 1 -> a T or + bar never steers the robot,
//          never turns after it. Robot holds its line and goes straight across.
//          (Real corners / ticks / Y-forks / finish square keep working.)
//          Finish square vs thin T bar is separated only by FINISH_MS (bar longer
//          than FINISH_MS under the sensors = finish).
//
//  NEW (T / BRANCH MODE, menu "T/branch"): IGNORE = go straight over T / + / side stubs.
//          TAKE = branch on the Priority side (LEFT/RIGHT) is taken when the stub reaches
//          the edge sensor and the main line continues after it; T / + bars turn to the
//          Priority side after the bar. Line that ENDS = corner (unchanged).
//          Use IGNORE on tracks with only illusions, TAKE on tracks with real branches.
//
//  NEW (MENU): "Gap time" item. LEFT/RIGHT = -/+ 10 ms per click (hold = repeat),
//          range 50..1000 ms. Saved with SAVE (flash).
//
//  NEW (INVERTED ZONE): white line on a black background (black block with a thin
//          white line through it). Detected every loop: many sensors black AND a
//          narrow white gap with black on BOTH sides -> the white gap is the line.
//          Robot follows the white line through the block and continues on the
//          black line after it. Finish / T-bar detection is blocked inside the zone
//          and for INV_HOLD_MS after it, so the block is never taken as finish.
//          Works in both polarities (also a black line inside a white zone when Invert ON).
//
//  NEW (MENU v2): grouped sub-menus -> PID tuning / Speed / Turns-corner / Line sensor /
//          Gap-T-Zone / System. Almost every tuning value is now in the menu (no re-upload).
//          Selected row is inverted, header shows position (3/7), scroll bar on the right.
//          OK on a number = big edit screen. System: motor dir, motor test, cal speed,
//          start delay countdown, live timer ON/OFF, reset values.
//          SAVE mechanism unchanged (same flash sector, magic, CRC, verify).
//
//  NEW (ALL-BLACK AUTO STOP): if ALL sensors see black (finish box) the robot stops
//          by itself, in ANY run mode (PID / GAP / CORNER / U-TURN / TURN / JUNCTION).
//          Needs ALL_BLACK_MS (30 ms) of continuous full-black, so one noisy read
//          does not stop it. Only active after the robot has been on the normal
//          narrow line once (armed), so starting inside the black start box does
//          NOT stop it. Follows the menu "Stop at end" switch. The stopwatch
//          freezes and shows FINISH time (same screen as the old finish stop).
//          Everything else (old finish pattern, menu, PID...) is unchanged.
//
//  NEW (SAVE LIST): pressing OK on SAVE first shows a list of every value that is
//          different from the data stored in flash ("Kp 0.030>0.045"), plus
//          "Calibration NEW" if the sensors were calibrated since the last save.
//          UP / DOWN = scroll, OK = save now, LEFT = cancel (nothing is written).
//          After a successful save the list starts empty again. The flash layout,
//          magic, CRC and verify are NOT changed -> old saved data still loads.
//
//  NEW (v4 EXTRAS) - software-only features, all in the new menu group "Extras":
//   1) BATTERY: voltage + % shown in "Battery info" (Extras).
//      Needs a voltage divider from the battery to pin BAT_PIN (PB1):
//          battery+ --[R1]--+--[R2]-- GND      PB1 = junction of R1 / R2
//          Div ratio = (R1+R2)/R2   (20k/10k -> 3.00).  Keep the pin below 3.3 V:
//          2S (8.4 V) needs ratio >= 2.6, 3S (12.6 V) needs ratio >= 3.9.
//      Set "Cells (S)" and "Div ratio" in Extras. "Battery info" shows the live
//      voltage: compare with a multimeter and adjust Div ratio (UP/DOWN) until it matches.
//      "Warn below": RUN asks for confirmation when the battery % is lower than this.
//      "Batt comp": scales motor PWM up as the battery drains (cells*4.0 V = 1.00),
//      so the speed stays similar (software substitute for an encoder). Default OFF.
//      % is a Li-ion / LiPo resting-voltage estimate (readings sag while motors run).
//   2) SMART BRAKE: short reverse pulse when the speed has to drop a lot before a
//      sharp curve. Brake drop = speed drop that triggers it, power / time = pulse.
//      Default OFF (turn it on in Extras and tune power / time on the track).
//   3) LAP COUNTER + BEST TIME: every finish stop shows "Lap n", the lap time,
//      the best time (NEW! when beaten) and the previous lap. "Lap stats" in Extras
//      shows them again (UP = reset). Kept in RAM only (cleared on power off).
//   NOTE: Settings got new fields and SAVE_MAGIC was changed -> the FIRST time after
//   uploading this version the old flash data is ignored: calibrate once and SAVE.
//   NOT possible by software alone (need extra hardware): gyro (MPU6050) recovery,
//   Bluetooth telemetry (HC-05), IR auto-start, motor encoders.
//
//  UPDATE (Venom LFR): main menu title is "Venom LFR". The battery voltage / % / "BAT ?"
//          is no longer drawn in the main menu header. Everything else is unchanged.
//
//  TUNE (hard tracks):
//   - ACUTE ANGLE: short hard brake before the corner pivot (CORNER_BRAKE_MS) so the
//     robot does not overshoot; a slow robot is not braked.
//   - GAP ON A CURVE: inside a gap the robot keeps the curve it was driving (arc),
//     not only straight. On a straight it is still exactly straight (same as before).
//   - T-END (IGNORE mode): + crossing -> straight (as before). T where the line ENDS
//     after the bar -> turns to the Priority side (CENTER = last direction) instead of
//     driving into a gap and U-turning.
//   - THICK LINE: line width is learned at the start of every run (before the robot is
//     armed). Normal lines keep the old values; a thick line (5..10 sensors) is no
//     longer taken as a stub. No new menu item, saved data stays valid.
//
//  UPDATE (menu thresholds + run report):
//   - "Err limit" (PID tuning), "Full bar" and "Finish cnt" (Line sensor) are now in the
//     menu (were RAW_ERR_LIMIT / WIDE_FULL / FINISH_COUNT). Defaults = old values.
//   - "Run report" (Extras): what happened in the last run - time, how it ended,
//     gaps (found again), corners, U-turns, turns, white zones, max error, loop time.
//     RAM only, no hardware needed, the run itself is not changed.
//   NOTE: Settings got new fields and SAVE_MAGIC was changed -> the FIRST time after
//   uploading this version the old flash data is ignored: calibrate once and SAVE.
// =====================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define USE_FLASH_SAVE 1        // set 0 if flash save gives compile error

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

#define BAT_PIN PB1             // battery voltage divider (see header notes) - free analog pin

// ---------------- Config ----------------
#define NUM_SENSORS      16
#define MOTOR_A_DIR       (cfg.flipA ? -1 : 1)   // menu System > Motor L dir   (A = LEFT)
#define MOTOR_B_DIR       (cfg.flipB ? -1 : 1)   // menu System > Motor R dir   (B = RIGHT)

// ---- Auto calibration config ----
#define AUTO_CALIBRATE   1
#define AUTO_CAL_ON_RUN  0      // 0 = RUN starts directly if already calibrated (calibrates only when needed)
                                // 1 = old behaviour: RUN always calibrates first
#define AUTO_POLARITY    1
#define CAL_SPEED       cfg.calSpd      // menu System > Cal speed
#define CAL_MIN_MS    2200
#define CAL_MAX_MS    6000
#define FIND_MS       4000
#define FIND_SPEED  CAL_SPEED
#define WIDE_SUM      7000
#define RUN_AUTO_FIX_INVERT 1
#define IGNORE_T_JUNCTION   (cfg.jmode == 0)  // menu "T/branch": IGNORE = T / + bars and side stubs never steer the robot
                                              //                  TAKE   = take branches on the Priority side (LEFT / RIGHT)
#define SUBSENSOR_INTERP    1   // 1 = smooth analog line position between sensors (less jitter / wobble)
                                // 0 = old digital blob centre

// ---- junction priority ----
enum Priority : uint8_t { PRIO_CENTER = 0, PRIO_LEFT = 1, PRIO_RIGHT = 2 };
#define DEFAULT_PRIORITY  PRIO_RIGHT    // initial side (change from OLED menu)
const char *prioNames[3] = {"CENTER", "LEFT", "RIGHT"};

struct Preset {                 // one speed / PID preset (menu: Presets)
  int   maxS, baseS, minS;
  float kp, kd, kpT, kdT;
};

struct Settings {
  float kp = 0.030f;            // same as ESP32
  float ki = 0.000f;
  float kd = 0.45f;
  int   base = 160;             // BASE_SPEED
  int   maxSpd = 255;           // MAX_SPEED
  int   minSpd = 120;           // MIN_SPEED
  bool  invert = false;
  bool  reverse = false;
  uint8_t priority = DEFAULT_PRIORITY;
  uint16_t gapMs = 300;         // gap crossing time (menu: "Gap time", step 10 ms)
  uint8_t  jmode = 0;           // 0 = IGNORE T / branches (go straight), 1 = TAKE priority-side branches

  // ---- menu v2 values (defaults = old fixed values) ----
  int   deadband  = 300;        // PID tuning
  float errF      = 0.30f;
  float dF        = 0.20f;
  int   accel     = 6;          // Speed
  int   decel     = 15;
  int   slew      = 25;
  int   sharpErr  = 2900;       // Turns / corner
  int   sharpOut  = 170;
  int   sharpIn   = -80;
  int   pivotFast = 130;
  int   pivotSlow = -90;
  uint16_t cornerMs = 900;
  int   uturnSpd  = 120;
  int   blackTh   = 500;        // Line sensor
  uint16_t finishMs = 100;
  uint8_t  stopEnd  = 1;
  int   gapSpd    = 120;        // Gap / T / Zone
  uint8_t  invOn       = 1;
  uint8_t  invMinBlack = 10;
  uint16_t invHold     = 250;
  uint8_t  flipA      = 0;      // System
  uint8_t  flipB      = 0;
  int      calSpd     = 90;
  uint8_t  startDelay = 0;
  uint8_t  liveTimer  = 1;

  // ---- v4 extras (menu: Extras) ----
  uint8_t  sbOn     = 0;        // smart brake (reverse pulse)
  int      sbPwr    = 100;
  uint16_t sbMs     = 30;
  int      sbDrop   = 30;
  uint8_t  batOn    = 1;        // battery monitor
  uint8_t  batCells = 2;
  float    batRatio = 3.00f;    // (R1+R2)/R2 of the divider
  int      batWarn  = 15;       // % : warn before RUN
  uint8_t  batComp  = 0;        // PWM compensation for battery drain

  // ---- thresholds moved to the menu (defaults = old fixed values) ----
  int      rawErrLim = 2000;    // PID tuning > Err limit   (was RAW_ERR_LIMIT)
  uint8_t  wideFull  = 14;      // Line sensor > Full bar   (was WIDE_FULL)
  uint8_t  finishCnt = 14;      // Line sensor > Finish cnt (was FINISH_COUNT)

  // ---- turbo steering (menu: PID tuning) ----
  float    kpT = 0.020f;        // Turbo Kp (straight line at MAX speed)
  float    kdT = 0.60f;         // Turbo Kd

  // ---- turbo / line lock tuning (menu: Turbo/Lock) ----
  uint8_t  tbOn     = 1;        // turbo ON / OFF
  int      tbErr    = 250;      // |error| below this = straight
  uint16_t tbMs     = 150;      // straight this long -> turbo starts
  int      tbExit   = 1000;     // |error| above this -> turbo stops
  uint8_t  baseEnd  = 30;       // curve memory % up to this = BASE speed
  uint8_t  minStart = 60;       // curve memory % from this = MIN speed
  int      lockJump = 1400;     // line lock: jump that is ignored
  uint16_t lockHold = 30;       // line lock: how long it is ignored (0 = lock OFF)
  int      forkSlew = 200;      // Y-fork: max line position change per loop

  // ---- presets (menu: Presets): SAFE / NORMAL / FAST ----
  Preset   pre[3] = {
    {200, 140, 100, 0.030f, 0.45f, 0.015f, 0.50f},
    {230, 160, 115, 0.030f, 0.45f, 0.020f, 0.60f},
    {255, 170, 120, 0.030f, 0.50f, 0.020f, 0.70f}
  };
};
Settings cfg;
Settings savedCfg;              // copy of what is stored in flash (used by the SAVE list screen)
bool calDirty = false;          // true = calibrated since the last save

#define BASE_SPEED cfg.base
#define MIN_SPEED  cfg.minSpd
#define MAX_SPEED  cfg.maxSpd

// ---- types used in function signatures: MUST be above the first function ----
enum LineState { LINE_OK, LINE_LOST, LINE_ALL };

struct SaveData {
  uint32_t magic;
  Settings cfg;
  uint16_t minV[NUM_SENSORS];
  uint16_t maxV[NUM_SENSORS];
  uint8_t  calibrated;
  uint32_t crc;                         // must stay last
};

// menu row types: used in function signatures, so they MUST be above the first function too
enum Kind : uint8_t { K_ACT, K_SUB, K_F, K_I, K_U16, K_U8, K_B };
struct Item {
  const char *name;
  uint8_t kind;
  uint8_t id;                    // action id (K_ACT) or group id (K_SUB)
  void *ptr;                     // the value inside cfg
  float step, lo, hi;
  uint8_t dec;                   // decimals for float values
  const char *unit;
  const char *const *labels;     // names for choice values (nullptr = plain number)
};

// -1 = left, +1 = right, 0 = center (old behaviour)
int prioDir() {
  if (cfg.priority == PRIO_LEFT)  return -1;
  if (cfg.priority == PRIO_RIGHT) return 1;
  return 0;
}

Adafruit_SSD1306 oled(128, 64, &Wire, -1);

// =====================================================================
//  ESP32 v3 TUNING (same names / same values)
//  Sensor-count dependent values are doubled (16 sensors instead of 8).
// =====================================================================
const float STEP = 7000.0f / (NUM_SENSORS - 1);   // weight spacing -> error range +-3500
float weights[NUM_SENSORS];

const float CURVE_START = 600.0;
const float CURVE_FULL  = 2500.0;
const float D_START     = 150.0;
const float D_FULL      = 900.0;

// ---- illusion rejection ----
int         LINE_W      = 4;       // normal line width in sensors (ESP32: 2 of 8)   (auto: thick line)
int         LINE_W_MAX  = 6;       // up to this = normal line   (ESP32: 3 of 8)   (auto: thick line)
#define WIDE_FULL ((int)cfg.wideFull)   // full bar / finish square (menu: Line sensor > Full bar)
int         STUB_MIN_W  = 8;       // stub memory min width      (ESP32: 4 of 8)   (auto: thick line)
const int   THICK_MAX     = 10;    // thickest line that can be learned (sensors)
const int   THICK_CONFIRM = 20;    // loops (x3 ms) the same thick width must be seen before arming
const float AMBIG_DIFF  = 1000.0;
const unsigned long STUB_CORNER_MS = 100;
#define BLACK_THRESH (cfg.blackTh)   // menu: Line sensor > Black level

// ---- smoothing ----
#define ERR_FILTER (cfg.errF)   // menu: PID tuning > Err filter
#define D_FILTER (cfg.dF)   // menu: PID tuning > D filter
const float CORR_FILTER   = 0.50;
#define DEADBAND ((float)cfg.deadband)   // menu: PID tuning > Deadband
#define RAW_ERR_LIMIT ((float)cfg.rawErrLim)   // menu: PID tuning > Err limit
#define ACCEL_STEP (cfg.accel)   // menu: Speed > Accel step
const int ACCEL_SOFT   = 3;
#define DECEL_STEP (cfg.decel)   // menu: Speed > Decel step
#define WHEEL_SLEW (cfg.slew)   // menu: Speed > Wheel slew
const int INNER_MIN    = 0;

// ---- brake ----
const bool BRAKE_ENABLE = false;
const int  BRAKE_DROP   = 70;

// ---- sharp turn ----
#define SHARP_ERR ((float)cfg.sharpErr)   // menu: Turns > Sharp err
#define SHARP_OUTER (cfg.sharpOut)   // menu: Turns > Sharp outer
#define SHARP_INNER (cfg.sharpIn)   // menu: Turns > Sharp inner
const int   SHARP_DECEL = 15;

// ---- STRAIGHT-LINE TURBO (menu: Speed > Max speed / Min speed) ----
//  |smoothError| < STRAIGHT_ERR for STRAIGHT_MS -> both wheels = MAX speed.
//  Anything else (turn, angle, Y-fork, corner, sharp turn) -> MIN speed.
#define STRAIGHT_ERR     ((float)cfg.tbErr)             // menu: Turbo/Lock > Turbo err
#define STRAIGHT_MS      ((unsigned long)cfg.tbMs)      // menu: Turbo/Lock > Turbo time
#define HARD_BASE_END    ((float)cfg.baseEnd / 100.0f)  // menu: Turbo/Lock > Base end   (curve memory up to this = BASE speed)
#define HARD_MIN_START   ((float)cfg.minStart / 100.0f) // menu: Turbo/Lock > Min start  (from this = MIN speed)
#define TURBO_EXIT_ERR   ((float)cfg.tbExit)            // menu: Turbo/Lock > Turbo exit (hysteresis -> no speed hunting)
const float TURBO_HARD_IN   = 0.20f;     // turbo may start only if curve memory is below this
const float TURBO_HARD_OUT  = 0.40f;     // turbo stops if curve memory rises above this

// ---- LINE LOCK + smooth priority ----
#define LOCK_JUMP     ((float)cfg.lockJump)            // menu: Turbo/Lock > Lock jump
#define LOCK_HOLD_MS  ((unsigned long)cfg.lockHold)    // menu: Turbo/Lock > Lock hold (0 = OFF)
#define FORK_SLEW     ((float)cfg.forkSlew)            // menu: Turbo/Lock > Fork slew

// ---- junction (disabled: this track has only illusions) ----
const bool ENABLE_JUNCTION = false;
const int JUNCTION_COUNT   = 12;   // ESP32: 6 of 8
const int JUNCTION_CONFIRM = 2;
const unsigned long JUNCTION_COOLDOWN_MS = 300;
const int JUNCTION_SPEED = 120;
const unsigned long JUNCTION_MIN_MS = 25;
const unsigned long JUNCTION_MAX_MS = 400;
const bool PREFER_LEFT = false;    // (not used any more -> cfg.priority)

const int PRE_WIDE_COUNT = 8;      // ESP32: 4 of 8
const unsigned long CHECK_SLOW_MS = 250;
const unsigned long CHECK_RAMP_MS = 400;

// ---- finish square ----
#define STOP_AT_END (cfg.stopEnd != 0)   // menu: Line sensor > Stop at end
#define FINISH_COUNT ((int)cfg.finishCnt)   // menu: Line sensor > Finish cnt
#define FINISH_MS ((unsigned long)cfg.finishMs)   // menu: Line sensor > Finish time

// ---- ALL-BLACK auto stop (finish box: every sensor sees black) ----
//  Works in every run mode. Stops the robot by itself after ALL_BLACK_MS of
//  continuous full-black. Only after the robot was armed (seen a normal narrow
//  line), so the black START box does not stop it.
const unsigned long ALL_BLACK_MS = 30;

// ---- side branch (menu T/branch = TAKE) ----
// A branch = asymmetric wide blob that reaches the outer sensor on its side AND the
// main line continues after it. Short ticks / stubs that do not reach the edge are ignored.
const int BRANCH_CONFIRM = 3;                         // loops the stub must be seen
const unsigned long BRANCH_PENDING_MAX_MS = 700;      // give up if the stub never ends

// ---- inverted zone (white line on black background) ----
#define INV_MIN_BLACK ((int)cfg.invMinBlack)   // menu: Gap/T/Zone > WZ min black
const int INV_GAP_MAX   = 5;           // white line width in sensors: 1..this
const int INV_SIDE_MIN  = 3;           // black on EACH side of the white gap (rejects Y-forks / 2 lines)
const int INV_CONFIRM   = 2;           // loops in a row before entering the zone (noise filter)
#define INV_HOLD_MS ((unsigned long)cfg.invHold)   // menu: Gap/T/Zone > WZ hold

// ---- gap / dead end ----
//  GAP_MS     : how long the robot drives STRAIGHT looking for the line
//               on the other side of a gap.  distance = speed * time.
//               Longer gap on the track -> increase GAP_MS (e.g. 350, 400).
//               If it overshoots / U-turns too late -> decrease it.
//  GAP_SPEED  : straight speed inside the gap (lower = more accurate distance).
//  GAP_STRAIGHT_ERR : if the last error before losing the line was smaller
//               than this and no wide stub was seen, it is a GAP (go straight)
//               even if error was a bit above CORNER_ERR.
const float CORNER_ERR = 1000.0;
#define GAP_MS ((unsigned long)cfg.gapMs)   // set from OLED menu "Gap time" (10 ms per click)
#define GAP_SPEED (cfg.gapSpd)   // menu: Gap/T/Zone > Gap speed
const float GAP_STRAIGHT_ERR = 1600.0;     // gap if |error| below this and no stub
const float GAP_CURVE_HARD   = 0.30;       // was in a curve (hardness >= this) AND |error| >= CORNER_ERR -> CORNER
#define CORNER_PIVOT_MAX_MS ((unsigned long)cfg.cornerMs)   // menu: Turns > Corner time
#define PIVOT_FAST (cfg.pivotFast)   // menu: Turns > Pivot fast
#define PIVOT_SLOW (cfg.pivotSlow)   // menu: Turns > Pivot slow
#define UTURN_SPEED (cfg.uturnSpd)   // menu: Turns > U-turn speed
const unsigned long UTURN_MIN_MS = 150;
const unsigned long CORNER_BRAKE_MS = 40;  // hard brake before a corner pivot (acute angles: no overshoot)
const int   CORNER_BRAKE_MIN_DROP = 20;    // only brake if the robot is this much faster than MIN speed
const float GAP_ARC_MIN = 0.08;            // smaller steering than this = drive the gap perfectly straight
const float GAP_ARC_MAX = 0.45;            // strongest curve kept inside a gap
const unsigned long BAR_END_MS = 150;      // line lost this soon after a T bar = T-end -> turn
const unsigned long UTURN_MAX_MS = 3000;

// ---- junction turn ----
const int TURN_SPEED = 110;
const unsigned long TURN_MAX_MS = 1200;

const unsigned long LOOP_US = 3000;

// live stopwatch on OLED while running. One OLED redraw blocks the loop ~20 ms (I2C),
// so it is drawn only every RUN_DISPLAY_MS and ONLY when the robot is calm
// (PID mode, on a straight). Final / frozen time is always shown at the end.
const unsigned long RUN_DISPLAY_MS = 400;

// ---- mask groups (16 sensors; ESP32 used 2 of 8 -> here 4 of 16) ----
const uint16_t M_EDGES  = 0x8001;  // both outer sensors
const uint16_t M_LEFT   = 0x000F;
const uint16_t M_RIGHT  = 0xF000;
const uint16_t M_CENTER = 0x03C0;  // sensors 6..9
int ARM_COUNT           = 6;       // ESP32: 3 of 8   (auto: thick line)
int CENTER_MAX_CNT      = 8;       // ESP32: 4 of 8   (auto: thick line)

// normal line = old values; thick line (learned in readLine) = wider limits
void setLineWidth(int w) {
  if (w <= 4) { LINE_W = 4; LINE_W_MAX = 6; STUB_MIN_W = 8; ARM_COUNT = 6; CENTER_MAX_CNT = 8; return; }
  LINE_W = w;
  LINE_W_MAX = w + 2;
  STUB_MIN_W = min(w + 4, 13);
  ARM_COUNT = w + 2;
  CENTER_MAX_CNT = w + 4;
}

// ---------------- Modes ----------------
enum Mode { M_PID, M_JUNCTION, M_GAP, M_CORNER, M_UTURN, M_TURN, M_END };
Mode mode = M_PID;

// ---------------- Junction memory ----------------
const int A_S = 0, A_L = 1, A_B = 2, A_R = 3;
struct Junction {
  bool ex[4];
  bool tried[4];
  int taken;
};
const int MAX_J = 40;
Junction stackJ[MAX_J];
int sp = 0;

// ---------------- Run variables ----------------
float error = 0, smoothError = 0, previousError = 0;
float integral = 0, derivative = 0, correction = 0, corrPrev = 0;
float hardness = 0;
unsigned long calmSince = 0;
unsigned long slowUntil = 0;
bool lineFound = false;
bool prevFound = false;
bool wasLost = true;
bool sharpMode = false;
bool backtracking = false;
bool armed = false;
bool stubWide = false;
int stubDir = 0;
int lastStubDir = 0;
unsigned long lastStubMs = 0;
int lastDirection = 0;
int activeCount = 0;
int maxRun = 0;
int wideLoops = 0;
uint16_t mask = 0;
unsigned long lostSince = 0;
unsigned long junctionCooldown = 0;
unsigned long jStart = 0;
unsigned long uStart = 0, turnStart = 0;
unsigned long wideStart = 0, lastWideMs = 0;
unsigned long allBlackStart = 0;         // when ALL sensors first saw black (0 = not now)
bool jHasL = false, jHasR = false;
int turnDir = 0, turnPhase = 0;
int currentBase = 0;
int curLeft = 0, curRight = 0;
bool botStopped = false;                 // true when bot stopped because line was lost
bool barPending = false;                 // full bar (T / +) seen, turn after it
int  branchEdge = 0;                     // -1/+1: wide stub reaches the LEFT/RIGHT edge sensor (set in readLine)
int  branchCnt = 0;                      // consecutive loops a priority-side branch was seen
bool branchPending = false;              // branch confirmed, waiting for the stub to end
int  branchDir = 0;
unsigned long branchMs = 0;
int  invCnt = 0;                         // consecutive loops an inverted (white line) pattern was seen
unsigned long invLastMs = 0;             // last time the robot followed a white line on black
bool invZone = false;                    // true while inside / just after an inverted zone
float gapK = 0;                          // curve kept inside a gap (0 = straight)
unsigned long cornerBrakeUntil = 0;      // short hard brake before corner / T-end pivot
unsigned long lastBarMs = 0;             // last time a T / + bar was under the sensors
int  thickCand = 0, thickCnt = 0;        // thick line learning
unsigned long straightSince = 0;         // TURBO: when |smoothError| first went below STRAIGHT_ERR (0 = not straight)
unsigned long straightLastMs = 0;        // TURBO: last time runPID() ran (detects PID pauses)
bool  turboOn = false;                   // TURBO active (hysteresis)
float corrT = 0;                         // TURBO steering correction (filtered)
unsigned long lockSince = 0;             // LINE LOCK: when the current jump was first seen (0 = none)
bool  forkNow = false;                   // Y-fork priority pick happened in this loop
int   turnSoft = 0;                      // 0 = hard pivot, 1 = soft corner turn, 2 = soft branch arc

// ---------------- Sensors ----------------
uint16_t raw[NUM_SENSORS];
uint16_t nval[NUM_SENSORS];     // normalized 0..1000 (1000 = on line)
uint16_t minV[NUM_SENSORS];
uint16_t maxV[NUM_SENSORS];
bool calibrated = false;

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

// median background level (makes brown / grey / uneven surfaces work)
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

// Old analog error (-100..+100). Used only by sensor view / find-line.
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

float pwmScale = 1.0f;                  // battery compensation (1.0 = off, only set while RUNNING)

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

// ----- ESP32-style helpers (used while running) -----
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

void brakePulse() { brakeHard(); }

bool brakeTick() {
  static bool t = false;
  t = !t;
  return BRAKE_ENABLE && t;
}

// ----- SMART BRAKE: short reverse pulse before a sharp curve (menu Extras) -----
unsigned long sbUntil = 0, sbCool = 0;

bool smartBrakeStart(int drop, unsigned long ms) {
  if (!cfg.sbOn || drop < cfg.sbDrop || ms < sbCool) return false;
  sbUntil = ms + cfg.sbMs;
  sbCool  = sbUntil + 400;              // wait before the next pulse
  curLeft = 0; curRight = 0;
  drive(-cfg.sbPwr, -cfg.sbPwr);
  return true;
}

// ----- BATTERY monitor (menu Extras) -----
float batV = 0;                         // volts (smoothed)
int   batPct = 0;                       // 0..100
bool  batValid = false;                 // false = no divider connected / nothing sensible read
bool  batInit = false;

int batPercentOf(float v) {             // Li-ion / LiPo resting voltage per cell -> %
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

// fast = true: no smoothing (first read, calibration screen, start of a run)
void updateBattery(bool fast) {
  if (!cfg.batOn) { batValid = false; return; }
  uint32_t s = 0;
  for (uint8_t i = 0; i < 16; i++) s += analogRead(BAT_PIN);
  float pin = ((float)s / 16.0f) * 3.3f / 4095.0f;
  float v = pin * cfg.batRatio;
  if (!batInit || fast) { batV = v; batInit = true; }
  else batV = 0.7f * batV + 0.3f * v;
  batValid = (batV / (cfg.batCells > 0 ? cfg.batCells : 1)) >= 2.0f;     // < 2 V per cell = nothing connected
  batPct = batValid ? batPercentOf(batV) : 0;
}

void fmtBatV(char *b, size_t n) {       // "7.9V"
  int t = (int)(batV * 10.0f + 0.5f);
  snprintf(b, n, "%d.%dV", t / 10, t % 10);
}

// ---------------- Buttons ----------------
enum { B_UP, B_LEFT, B_OK, B_RIGHT, B_DOWN };
const uint8_t btnPins[5] = {BTN_UP, BTN_LEFT, BTN_OK, BTN_RIGHT, BTN_DOWN};
bool ev[5];
bool prevDown[5];
uint32_t nextFire[5], lastEdge[5];

void scanButtons() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < 5; i++) {
    ev[i] = false;
    bool d = !digitalRead(btnPins[i]);
    if (d != prevDown[i]) {
      if (now - lastEdge[i] < 30) continue;
      lastEdge[i] = now;
      prevDown[i] = d;
      if (d) { ev[i] = true; nextFire[i] = now + 400; }
    } else if (d && now >= nextFire[i]) {
      ev[i] = true;
      nextFire[i] = now + 100;
    }
  }
}

void resyncButtons();                   // defined later (forward declaration)

void waitRelease(uint8_t pin) {
  while (!digitalRead(pin)) delay(10);
  delay(50);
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

const uint32_t SAVE_MAGIC = 0x4C465800u + NUM_SENSORS;   // settings layout v5 (menu thresholds added) -> old data is ignored once

// ---- Direct flash (HAL) : no EEPROM library, sector is chosen from the REAL chip size ----
static uint32_t flashBase   = 0;
static uint32_t flashSector = 0;
static uint16_t flashKb     = 0;
static char     saveErr[24] = "";

bool flashLocate() {
  flashKb = *(volatile uint16_t *)0x1FFF7A22UL;      // F4: flash size in KB (factory value)
  switch (flashKb) {
    case 128: flashSector = FLASH_SECTOR_4; flashBase = 0x08010000UL; return true;
    case 256: flashSector = FLASH_SECTOR_5; flashBase = 0x08020000UL; return true;   // F401CC
    case 384: flashSector = 6; flashBase = 0x08040000UL; return true;
    case 512: flashSector = 7; flashBase = 0x08060000UL; return true;   // F401CE
  }
  return false;
}

bool saveAll() {
#if USE_FLASH_SAVE
  saveErr[0] = 0;
  if (!flashLocate()) { snprintf(saveErr, sizeof(saveErr), "flash id %uK", flashKb); return false; }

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

  SaveData v;                                       // read back from real flash and verify
  memcpy(&v, (const void *)flashBase, sizeof(v));
  bool ok = (v.magic == SAVE_MAGIC && v.crc == d.crc && v.crc == calcCrc(v));
  if (!ok) snprintf(saveErr, sizeof(saveErr), "verify fail");
  return ok;
#else
  return false;
#endif
}

bool loadAll() {
#if USE_FLASH_SAVE
  if (!flashLocate()) return false;
  SaveData d;
  memcpy(&d, (const void *)flashBase, sizeof(d));
  if (d.magic != SAVE_MAGIC || d.crc != calcCrc(d)) return false;
  cfg = d.cfg;
  if (cfg.priority > PRIO_RIGHT) cfg.priority = DEFAULT_PRIORITY;   // safety
  if (cfg.gapMs < 50 || cfg.gapMs > 1000) cfg.gapMs = 300;           // safety
  if (cfg.jmode > 1) cfg.jmode = 0;                                  // safety
  if (cfg.batCells < 1 || cfg.batCells > 4) cfg.batCells = 2;        // safety
  if (!(cfg.batRatio >= 1.0f && cfg.batRatio <= 10.0f)) cfg.batRatio = 3.00f;   // safety
  if (cfg.rawErrLim < 500 || cfg.rawErrLim > 3500) cfg.rawErrLim = 2000;         // safety
  if (cfg.wideFull < 12 || cfg.wideFull > NUM_SENSORS) cfg.wideFull = 14;        // safety
  if (cfg.finishCnt < 10 || cfg.finishCnt > NUM_SENSORS) cfg.finishCnt = 14;     // safety
  if (cfg.tbOn > 1) cfg.tbOn = 1;                                                // safety
  if (cfg.tbErr < 100 || cfg.tbErr > 800) cfg.tbErr = 250;                       // safety
  if (cfg.tbMs < 50 || cfg.tbMs > 500) cfg.tbMs = 150;                           // safety
  if (cfg.tbExit < cfg.tbErr + 100 || cfg.tbExit > 2500) cfg.tbExit = 1000;      // safety
  if (cfg.baseEnd < 5 || cfg.baseEnd > 90) cfg.baseEnd = 30;                     // safety
  if (cfg.minStart < cfg.baseEnd + 5 || cfg.minStart > 100) cfg.minStart = 60;   // safety
  if (cfg.lockJump < 600 || cfg.lockJump > 3000) cfg.lockJump = 1400;            // safety
  if (cfg.lockHold > 200) cfg.lockHold = 30;                                     // safety
  if (cfg.forkSlew < 50 || cfg.forkSlew > 1000) cfg.forkSlew = 200;              // safety
  if (!(cfg.kpT >= 0 && cfg.kpT <= 0.2f)) cfg.kpT = 0.020f;                      // safety
  if (!(cfg.kdT >= 0 && cfg.kdT <= 5.0f)) cfg.kdT = 0.60f;                       // safety
  memcpy(minV, d.minV, sizeof(minV));
  memcpy(maxV, d.maxV, sizeof(maxV));
  calibrated = d.calibrated;
  savedCfg = cfg;                       // snapshot of what is in flash (for the SAVE list)
  calDirty = false;
  return true;
#else
  return false;
#endif
}

// ---------------- Calibration ----------------
void calibrateManual() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { minV[i] = 4095; maxV[i] = 0; }
  message("CALIBRATE", "Sweep over line", 0);
  oled.setCursor(0, 40); oled.print("OK = finish"); oled.display();
  waitRelease(BTN_OK);

  uint32_t lastDraw = 0;
  while (digitalRead(BTN_OK)) {
    readSensors();
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      if (raw[i] < minV[i]) minV[i] = raw[i];
      if (raw[i] > maxV[i]) maxV[i] = raw[i];
    }
    if (millis() - lastDraw > 200) {
      lastDraw = millis();
      uint8_t good = 0;
      for (uint8_t i = 0; i < NUM_SENSORS; i++)
        if (maxV[i] > minV[i] && (maxV[i] - minV[i]) >= 200) good++;
      oled.clearDisplay();
      oled.setCursor(0, 0);  oled.print("Sweep sensor...");
      oled.setCursor(0, 20); oled.print("Good sensors: ");
      oled.print(good); oled.print("/"); oled.print(NUM_SENSORS);
      oled.setCursor(0, 48); oled.print("OK = finish");
      oled.display();
    }
  }
  waitRelease(BTN_OK);

  uint8_t bad = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++)
    if (maxV[i] < minV[i] || (maxV[i] - minV[i]) < 200) bad++;
  calibrated = (bad < NUM_SENSORS / 2);
  if (calibrated) calDirty = true;                      // new calibration not saved yet
  if (bad == 0)        message("Calibration OK", "Save it in menu", 1000);
  else if (calibrated) { char b[24]; snprintf(b, sizeof(b), "%u weak sensors", bad); message("Calibration weak", b, 1500); }
  else                 message("Calibration FAIL", "Try again", 1500);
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

bool autoCalibrate() {
  waitRelease(BTN_OK);
  message("AUTO CALIBRATE", "Hands off! Starting", 1200);

  for (uint8_t i = 0; i < NUM_SENSORS; i++) { tMin[i] = 4095; tMax[i] = 0; }
  memset(calHist, 0, sizeof(calHist));

  message("CALIBRATING...", "Robot is spinning", 0);
  oled.setCursor(0, 40); oled.print("OK = cancel"); oled.display();

  digitalWrite(STBY, HIGH);
  bool cancelled = false;
  uint32_t t0 = millis();
  while (true) {
    uint32_t el = millis() - t0;
    if (!digitalRead(BTN_OK)) { cancelled = true; break; }

    int s = (el < 250) ? (int)(CAL_SPEED * el / 250) : CAL_SPEED;
    drive(s, -s);

    readSensors();
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      if (raw[i] < tMin[i]) tMin[i] = raw[i];
      if (raw[i] > tMax[i]) tMax[i] = raw[i];
      calHist[i][raw[i] >> 6]++;
    }

    if (el >= CAL_MIN_MS) {
      bool all = true;
      for (uint8_t i = 0; i < NUM_SENSORS; i++)
        if (tMax[i] <= tMin[i] || (tMax[i] - tMin[i]) < 200) { all = false; break; }
      if (all) break;
    }
    if (el >= CAL_MAX_MS) break;
  }
  brakeMotors();

  if (cancelled) { waitRelease(BTN_OK); message("Cancelled", "", 800); return false; }

  memcpy(minV, tMin, sizeof(minV));
  memcpy(maxV, tMax, sizeof(maxV));
  uint8_t bad = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++)
    if (maxV[i] < minV[i] || (maxV[i] - minV[i]) < 200) bad++;
  calibrated = (bad < NUM_SENSORS / 2);
  if (!calibrated) { message("Calibration FAIL", "Check line / sensors", 1500); return false; }
  calDirty = true;                                      // new calibration not saved yet

  polUnsure = false;
#if AUTO_POLARITY
  detectPolarity();
#endif
  return true;
}

bool calibrateAndConfirm() {
#if AUTO_CALIBRATE
  if (!autoCalibrate()) return false;
#else
  calibrateManual();
  if (!calibrated) return false;
#endif

  uint8_t weak = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++)
    if (maxV[i] < minV[i] || (maxV[i] - minV[i]) < 200) weak++;

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);  oled.print(weak ? "Calibrated (weak)" : "Calibration OK");
  oled.setCursor(0, 12); oled.print("Weak sensors: "); oled.print(weak);
  oled.setCursor(0, 24);
  if (polUnsure) oled.print("Line? check Invert");
  else {
    char b[24];
    snprintf(b, sizeof(b), "Invert %s%s", cfg.invert ? "ON" : "OFF", AUTO_POLARITY ? " (auto)" : "");
    oled.print(b);
  }
  oled.setCursor(0, 40); oled.print("OK = RUN now");
  oled.setCursor(0, 52); oled.print("Other = menu/edit");
  oled.display();

  while (true) {
    scanButtons();
    if (ev[B_OK]) return true;
    if (ev[B_UP] || ev[B_LEFT] || ev[B_RIGHT] || ev[B_DOWN]) return false;
    delay(5);
  }
}

// Calibrate only (no auto-run prompt) -> returns to menu.
// User can then change values or press RUN manually.
bool calibrateOnly() {
#if AUTO_CALIBRATE
  if (!autoCalibrate()) return false;
#else
  calibrateManual();
  if (!calibrated) return false;
#endif

  uint8_t weak = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++)
    if (maxV[i] < minV[i] || (maxV[i] - minV[i]) < 200) weak++;

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);  oled.print(weak ? "Calibrated (weak)" : "Calibration OK");
  oled.setCursor(0, 12); oled.print("Weak sensors: "); oled.print(weak);
  oled.setCursor(0, 24);
  if (polUnsure) oled.print("Line? check Invert");
  else {
    char b[24];
    snprintf(b, sizeof(b), "Invert %s%s", cfg.invert ? "ON" : "OFF", AUTO_POLARITY ? " (auto)" : "");
    oled.print(b);
  }
  oled.setCursor(0, 40); oled.print("Back to menu...");
  oled.display();
  delay(1200);

  waitRelease(BTN_OK);
  return true;
}

// ---------------- Sensor view ----------------
void viewSensors() {
  if (!calibrated) { message("Calibrate first!", "", 1000); return; }
  waitRelease(BTN_OK);
  while (digitalRead(BTN_OK)) {
    uint32_t tRd = micros();
    readSensors();
    uint32_t rdUs = micros() - tRd;          // time of ONE full sensor read
    float e = 0;
    LineState st = getError(e);
    oled.clearDisplay();
    uint8_t w = 128 / NUM_SENSORS;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      uint8_t h = (uint32_t)nval[i] * 40 / 1000;
      oled.fillRect(i * w, 46 - h, w - 1, h, SSD1306_WHITE);
    }
    oled.setCursor(0, 0);  oled.print("OK=back  rd ");
    oled.print(rdUs); oled.print("us");
    oled.setCursor(0, 54);
    if (st == LINE_OK)        { oled.print("err: "); oled.print(e, 1); }
    else if (st == LINE_ALL)  oled.print("all black");
    else                      oled.print("line lost");
    oled.display();
    delay(40);
  }
  waitRelease(BTN_OK);
}

// ---------------- Find line before RUN ----------------
static bool looksWrong(LineState st) {
  return st == LINE_ALL || (st == LINE_OK && lastLineSum > WIDE_SUM);
}

bool findLine() {
  float e = 0;
  readSensors();
  LineState st = getError(e);
#if RUN_AUTO_FIX_INVERT
  if (looksWrong(st)) {
    cfg.invert = !cfg.invert;
    readSensors();
    LineState st2 = getError(e);
    // keep the flipped polarity ONLY if it shows a real narrow line.
    // (robot standing in the black start/finish box would otherwise read
    //  all-white after the flip and keep a WRONG polarity)
    if (st2 == LINE_OK && !looksWrong(st2)) st = st2;
    else cfg.invert = !cfg.invert;                      // restore old polarity
  }
#endif
  if (st != LINE_LOST) return true;

  message("FINDING LINE", "Spinning...", 0);
  oled.setCursor(0, 40); oled.print("OK = cancel"); oled.display();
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
  message("Line not found", "Put bot on line", 1500);
  return false;
}

// =====================================================================
//  ESP32 v3 LOGIC  (ported)
// =====================================================================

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
  activeCount = count;
  mask = m;

  int run = 0; maxRun = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (m & (1u << i)) { run++; if (run > maxRun) maxRun = run; }
    else run = 0;
  }

  stubWide = false;
  stubDir = 0;
  branchEdge = 0;
  forkNow = false;

  // ---- INVERTED ZONE: white line on black background ----
  // many sensors black + a narrow WHITE gap that has black on BOTH sides = white line.
  // (white runs touching the array edge = normal background outside the block, ignored)
  {
    int ga = -1, gb = -1;
    if (cfg.invOn && count >= INV_MIN_BLACK && count < NUM_SENSORS) {
      float iref = prevFound ? error : 0.0;
      float bestD = 1e9;
      int i = 0;
      while (i < NUM_SENSORS) {
        if (!(m & (1u << i))) {
          int a = i;
          while (i < NUM_SENSORS && !(m & (1u << i))) i++;
          int b = i - 1;
          if (a > 0 && b < NUM_SENSORS - 1 && (b - a + 1) <= INV_GAP_MAX) {
            int lr = 0; for (int k = a - 1; k >= 0 && (m & (1u << k)); k--) lr++;
            int rr = 0; for (int k = b + 1; k < NUM_SENSORS && (m & (1u << k)); k++) rr++;
            if (lr >= INV_SIDE_MIN && rr >= INV_SIDE_MIN) {
              float d = fabsf((weights[a] + weights[b]) / 2.0f - iref);
              if (d < bestD) { bestD = d; ga = a; gb = b; }      // gap nearest the old line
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
      mask = gm;                                   // the white gap IS the line now
      activeCount = gb - ga + 1;
      maxRun = activeCount;

      float c = (weights[ga] + weights[gb]) / 2.0f;
      int lo = (ga > 0) ? ga - 1 : 0;
      int hi = (gb < NUM_SENSORS - 1) ? gb + 1 : NUM_SENSORS - 1;
      float sw = 0, sx = 0;
      for (int k = lo; k <= hi; k++) {             // analog centroid of the WHITE line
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
    float ref = prevFound ? error : 0.0;
    int pd = prioDir();                             // -1 left, +1 right, 0 center

    // 1) collect all blobs, pick the one nearest to the previous line position
    int bA[NUM_SENSORS / 2 + 1], bB[NUM_SENSORS / 2 + 1], nB = 0;
    int bestA = 0, bestB = 0;
    float bestDist = 1e9;
    bool blobLeft = false, blobRight = false;       // a separate path on each side?
    int i = 0;
    while (i < NUM_SENSORS) {
      if (m & (1u << i)) {
        int a = i;
        while (i < NUM_SENSORS && (m & (1u << i))) i++;
        int b = i - 1;
        if (nB < NUM_SENSORS / 2 + 1) { bA[nB] = a; bB[nB] = b; nB++; }
        float pa = weights[a], pb = weights[b];
        float dist;
        if (ref >= pa && ref <= pb) dist = 0;
        else dist = fminf(fabsf(pa - ref), fabsf(pb - ref));
        if (dist < bestDist) { bestDist = dist; bestA = a; bestB = b; }
        if (pb < ref) blobLeft = true;
        if (pa > ref) blobRight = true;
      } else {
        i++;
      }
    }

    // THICK LINE learning: before the robot is armed, one steady centred blob that is
    // wider than a normal line but does not touch the edges = this track's line width.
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

    // Y-fork (line split into a LEFT and a RIGHT path) -> follow priority side
    // (ignored when a blob already contains the old line position = T / + crossing, not a real fork)
    bool forkPicked = false;
    if (pd != 0 && nB >= 2 && blobLeft && blobRight && !(IGNORE_T_JUNCTION && bestDist == 0)) {
      if (pd < 0) { bestA = bA[0];      bestB = bB[0]; }
      else        { bestA = bA[nB - 1]; bestB = bB[nB - 1]; }
      lastStubDir = pd;
      lastStubMs = millis();
      forkPicked = true;
      forkNow = true;
    }

    // 2) decide where the REAL line is inside that blob
    int w = bestB - bestA + 1;
    float pa = weights[bestA], pb = weights[bestB];
    float c;

    if (w <= LINE_W_MAX) {
      c = (pa + pb) / 2.0;                          // normal line (digital centre)
#if SUBSENSOR_INTERP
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
#endif
    } else if (w >= WIDE_FULL) {
      c = ref;                                      // finish square / full bar: hold
      stubWide = true;
      lastBarMs = millis();                         // T / + bar seen (T-end check)
      if (pd != 0 && !IGNORE_T_JUNCTION) stubDir = pd;                    // T / + -> remember priority side
    } else {
      stubWide = true;                              // line + stub / tick / crossing
      float dA = fabsf(pa - ref);
      float dB = fabsf(pb - ref);
      if (fabsf(dA - dB) < AMBIG_DIFF) {
        // path goes out on BOTH sides (left + right)
        if (IGNORE_T_JUNCTION) {
          c = ref;                                  // T / + bar: ignore both sides, keep straight
          lastBarMs = millis();                     // T / + bar seen (T-end check)
        } else if (pd < 0) {                        // LEFT priority
          c = pa + (STEP / 2.0f) * (LINE_W - 1);
          stubDir = -1;
        } else if (pd > 0) {                        // RIGHT priority
          c = pb - (STEP / 2.0f) * (LINE_W - 1);
          stubDir = 1;
        } else {
          c = ref;                                  // CENTER: hold position (old)
        }
      } else if (dA < dB) {
        c = pa + (STEP / 2.0f) * (LINE_W - 1);      // line at LEFT end, stub goes right
        stubDir = 1;
        if (bestB == NUM_SENSORS - 1) branchEdge = 1;   // stub reaches right edge
      } else {
        c = pb - (STEP / 2.0f) * (LINE_W - 1);      // line at RIGHT end, stub goes left
        stubDir = -1;
        if (bestA == 0) branchEdge = -1;                // stub reaches left edge
      }
    }
    c = constrain(c, -3500.0f, 3500.0f);

    // ---- LINE LOCK: stay on the line we are following ----
    if (prevFound && !wasLost && mode == M_PID) {
      if (forkPicked) {                                   // Y-fork: move to the priority branch smoothly
        c = ref + constrain(c - ref, -FORK_SLEW, FORK_SLEW);
        lockSince = 0;
      } else if (w <= LINE_W_MAX && fabsf(c - ref) > LOCK_JUMP) {
        unsigned long nm = millis();                      // impossible jump = other line / noise
        if (lockSince == 0) lockSince = nm;
        if (nm - lockSince < LOCK_HOLD_MS) c = ref;       // keep the old line position for a short time
      } else {
        lockSince = 0;
      }
    } else {
      lockSince = 0;
    }

    if (stubWide && stubDir != 0 && w >= STUB_MIN_W) {
      lastStubDir = stubDir;
      lastStubMs = millis();
    }

    error = c;
    lineFound = true;
    if (fabsf(error) > 300) lastDirection = (error < 0) ? -1 : 1;
  } else {
    lineFound = false;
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
  if (fabsf(pErr) <= DEADBAND) pErr = 0;
  else pErr -= (pErr > 0 ? DEADBAND : -DEADBAND);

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

void runPID(unsigned long ms) {
  calculatePID();
  updateHardness(ms);

  // smart brake pulse still running -> keep the short reverse pulse
  if (ms < sbUntil) {
    curLeft = 0; curRight = 0;
    drive(-cfg.sbPwr, -cfg.sbPwr);
    return;
  }

  // ---- TURBO: straight line = MAX speed (menu: Speed > Max speed) ----
  // Gentle PD steering is kept at MAX speed (menu: Turbo Kp / Turbo Kd) -> no drifting, no wobble.
  // Hysteresis: starts after STRAIGHT_MS of straight line, stops only above TURBO_EXIT_ERR.
  if (ms - straightLastMs > 60) { straightSince = 0; turboOn = false; corrT = 0; }   // PID was paused
  straightLastMs = ms;
  float aErr = fabsf(smoothError);
  if (!cfg.tbOn) {                              // Turbo OFF (menu): no MAX-speed boost
    turboOn = false;
    straightSince = 0;
  } else if (turboOn) {
    if (aErr > TURBO_EXIT_ERR || hardness > TURBO_HARD_OUT) { turboOn = false; straightSince = 0; }
  } else if (aErr < STRAIGHT_ERR && hardness < TURBO_HARD_IN) {
    if (straightSince == 0) straightSince = ms;
    if (ms - straightSince >= STRAIGHT_MS) { turboOn = true; corrT = 0; }
  } else {
    straightSince = 0;
  }
  if (turboOn) {
    float rawT = cfg.kpT * smoothError + cfg.kdT * derivative;
    rawT = constrain(rawT, -90.0f, 90.0f);
    corrT = 0.5f * rawT + 0.5f * corrT;
    currentBase = MAX_SPEED;                    // when a turn comes, slowing down starts from here
    int tl = constrain(MAX_SPEED + (int)corrT, INNER_MIN, MAX_SPEED);
    int tr = constrain(MAX_SPEED - (int)corrT, INNER_MIN, MAX_SPEED);
    setMotors(tl, tr);
    return;
  }

  if (fabsf(smoothError) >= SHARP_ERR) {
    markHard(1.0);
    sharpMode = true;

    int drop = currentBase - MIN_SPEED;
    currentBase = max(MIN_SPEED, currentBase - SHARP_DECEL);
    if (drop > BRAKE_DROP && brakeTick()) {
      brakePulse();
      return;
    }
    if (smartBrakeStart(drop, ms)) return;

    float k = (BASE_SPEED > MIN_SPEED) ? (float)(currentBase - MIN_SPEED) / (BASE_SPEED - MIN_SPEED) : 0;
    if (k < 0) k = 0;
    if (k > 1) k = 1;
    int inner = (int)(SHARP_INNER * (1.0 - k));

    if (smoothError < 0) setMotors(inner, SHARP_OUTER);
    else                 setMotors(SHARP_OUTER, inner);
    return;
  }

  // ---- 3 SPEED LEVELS (menu: Speed) ----
  //   straight line                    = MAX speed  (turbo, above)
  //   light curve                      = BASE speed
  //   sharp turn / Y-fork / angle      = MIN speed
  // hardness (curve memory): <= HARD_BASE_END -> BASE, >= HARD_MIN_START -> MIN, smooth in between
  float kDen = HARD_MIN_START - HARD_BASE_END;
  if (kDen < 0.05f) kDen = 0.05f;
  float kk = (hardness - HARD_BASE_END) / kDen;
  if (kk < 0) kk = 0;
  if (kk > 1) kk = 1;
  int targetBase = BASE_SPEED - (int)((BASE_SPEED - MIN_SPEED) * kk);
  if (ms < slowUntil && targetBase > JUNCTION_SPEED) targetBase = JUNCTION_SPEED;
  if (targetBase < MIN_SPEED) targetBase = MIN_SPEED;

  if (targetBase < currentBase) {
    int drop = currentBase - targetBase;
    currentBase = max(targetBase, currentBase - DECEL_STEP);
    if (drop > BRAKE_DROP && brakeTick()) {
      brakePulse();
      return;
    }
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

// ---------- junction logic (only used if ENABLE_JUNCTION = true) ----------
void startTurn(int dir, unsigned long ms, int soft = 0) {
  turnSoft = soft;
  mode = M_TURN;
  turnDir = dir;
  turnStart = ms;
  turnPhase = 0;
}

void applyMove(int rel, unsigned long ms) {
  if (rel == 1)      startTurn(-1, ms);
  else if (rel == 3) startTurn(1, ms);
  else { mode = M_PID; markHard(0.5); markCheckpoint(ms); }
}

void startJunction(unsigned long ms) {
  mode = M_JUNCTION;
  jStart = ms;
  jHasL = (mask & M_LEFT) != 0;
  jHasR = (mask & M_RIGHT) != 0;
  wasLost = true;
  wideLoops = 0;
}

void finishJunction(unsigned long ms) {
  junctionCooldown = ms + JUNCTION_COOLDOWN_MS;
  bool hasS = lineFound;

  if (!backtracking) {
    int pick = -1;
    if (hasS)                 pick = A_S;
    else if (jHasL && jHasR)  pick = (cfg.priority == PRIO_LEFT) ? A_L : A_R;   // menu priority
    else if (jHasL)           pick = A_L;
    else if (jHasR)           pick = A_R;

    if (pick < 0) {
      lostSince = ms;
      gapK = 0;
      mode = M_GAP;
      return;
    }

    Junction j;
    for (int k = 0; k < 4; k++) { j.ex[k] = false; j.tried[k] = false; }
    j.ex[A_S] = hasS;
    j.ex[A_L] = jHasL;
    j.ex[A_R] = jHasR;
    j.ex[A_B] = true;
    j.tried[A_B] = true;
    j.tried[pick] = true;
    j.taken = pick;
    if (sp < MAX_J) stackJ[sp++] = j;

    int rel = (pick == A_S) ? 0 : (pick == A_L ? 1 : 3);
    applyMove(rel, ms);
  } else {
    if (sp == 0) { mode = M_PID; markHard(0.5); markCheckpoint(ms); return; }

    Junction &j = stackJ[sp - 1];
    int X = j.taken;
    int D = -1;

    if (j.ex[A_S] && !j.tried[A_S]) D = A_S;
    else if (j.ex[A_L] && !j.tried[A_L]) D = A_L;
    else if (j.ex[A_R] && !j.tried[A_R]) D = A_R;

    if (D < 0) {
      D = A_B;
      sp--;
    } else {
      j.tried[D] = true;
      j.taken = D;
      backtracking = false;
    }

    int rel = (D - X + 6) % 4;
    applyMove(rel, ms);
  }
}

// ---------- finish check ----------
void checkFinish(unsigned long ms) {
  if (mode == M_END) return;

  // ---- ALL-BLACK AUTO STOP ----
  // every sensor sees black (finish box) -> stop by itself, in ANY mode.
  // armed = the robot already drove on a normal narrow line, so the black START box
  // does not stop it. activeCount is 16 only for a real full-black read (the white-line
  // zone logic never runs with 16 black sensors).
  if (STOP_AT_END && armed && activeCount >= NUM_SENSORS) {
    if (allBlackStart == 0) allBlackStart = ms;
    if ((ms - allBlackStart) >= ALL_BLACK_MS) {
      mode = M_END;
      brakeHard();
      return;
    }
  } else {
    allBlackStart = 0;
  }

  bool okMode = (mode == M_PID || mode == M_JUNCTION || mode == M_GAP);
  if (!armed || !okMode) { wideStart = 0; return; }

  if (isFinishPattern()) {
    if (wideStart == 0) wideStart = ms;
    if (STOP_AT_END && (ms - wideStart) >= FINISH_MS) {
      mode = M_END;
      brakeHard();
    }
  } else if (wideStart != 0) {
    lastWideMs = ms - wideStart;
    wideStart = 0;
  }
}

// ---------- mode handlers ----------
void handlePID(unsigned long ms) {
  // a full bar (T / + junction) just ended -> turn to the priority side.
  // (finish square never gets here: it stops after FINISH_MS while still on the bar)
  if (barPending && !isFinishPattern() && (!lineFound || activeCount <= CENTER_MAX_CNT)) {
    barPending = false;
    int pd = prioDir();
    if (pd != 0) {
      integral = 0;
      wasLost = true;
      wideLoops = 0;
      currentBase = MIN_SPEED;
      markHard(1.0);
      startTurn(pd, ms, 1);
      return;
    }
  }

  // ---- side branch (TAKE mode): stub over AND main line continues -> turn onto the branch ----
  // (if the line ends instead = a real corner -> normal CORNER logic below)
  if (branchPending) {
    if (ms - branchMs > BRANCH_PENDING_MAX_MS || !lineFound) {
      branchPending = false;
    } else if (maxRun <= LINE_W_MAX && !isFinishPattern()) {
      branchPending = false;
      integral = 0;
      wasLost = true;
      wideLoops = 0;
      currentBase = MIN_SPEED;
      markHard(1.0);
      startTurn(branchDir, ms, 2);
      return;
    }
  }

  if (!lineFound) {
    integral = 0;
    wasLost = true;
    wideLoops = 0;
    lostSince = ms;
    float hardBefore = hardness;        // curve memory BEFORE markHard() overwrites it
    markHard(1.0);

    // T-END (IGNORE mode): line ended right after a T bar -> turn (a + crossing never gets here)
    if (IGNORE_T_JUNCTION && armed && lastBarMs != 0 && ms - lastBarMs < BAR_END_MS) {
      int d = prioDir();
      if (d == 0) d = (lastDirection != 0) ? lastDirection : 1;
      lastBarMs = 0;
      cornerBrakeUntil = (currentBase - MIN_SPEED >= CORNER_BRAKE_MIN_DROP) ? ms + CORNER_BRAKE_MS : 0;
      currentBase = MIN_SPEED;
      startTurn(d, ms, 1);
      return;
    }

    // curve kept inside a gap (gap on a curve). Straight robot -> 0 -> perfectly straight.
    {
      float gbs = (currentBase > 60) ? (float)currentBase : 60.0f;
      gapK = constrain(correction / gbs, -GAP_ARC_MAX, GAP_ARC_MAX);
      if (fabsf(gapK) < GAP_ARC_MIN) gapK = 0;
    }

    // wide blob seen right before losing the line = real corner, not an illusion
    bool cornerHint = (lastStubMs != 0) && (ms - lastStubMs < STUB_CORNER_MS);
    if (cornerHint && lastStubDir != 0) lastDirection = lastStubDir;

    // GAP vs CORNER:
    //  - wide stub right before loss          -> CORNER
    //  - big error (>= GAP_STRAIGHT_ERR)      -> CORNER (line left sideways)
    //  - otherwise (robot fairly straight)    -> GAP (go straight over dashed gap)
    //  - was already in a curve (hardness) and |error| >= CORNER_ERR -> CORNER
    bool inCurve = (hardBefore >= GAP_CURVE_HARD);
    bool cornerNow = cornerHint || fabsf(error) >= GAP_STRAIGHT_ERR ||
                     (inCurve && fabsf(error) >= CORNER_ERR);
    mode = cornerNow ? M_CORNER : M_GAP;
    // acute angle: kill the speed first, then pivot (no overshoot)
    if (cornerNow && currentBase - MIN_SPEED >= CORNER_BRAKE_MIN_DROP) cornerBrakeUntil = ms + CORNER_BRAKE_MS;
    else cornerBrakeUntil = 0;
    return;
  }

  if (forkNow) markHard(0.6);           // Y-fork: slow down and take the Priority side smoothly

  if (activeCount <= ARM_COUNT) armed = true;

  // ---- side branch detection (TAKE mode, Priority LEFT / RIGHT) ----
  if (!IGNORE_T_JUNCTION && armed && !branchPending && prioDir() != 0) {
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

  if (ENABLE_JUNCTION) {
    bool touchesEdge = (mask & M_EDGES) != 0;
    bool isCenterBlack = (mask & M_CENTER) != 0;
    bool isWideBlob = (maxRun >= JUNCTION_COUNT);
    if (isCenterBlack && activeCount <= CENTER_MAX_CNT) isWideBlob = false;

    if (armed && maxRun >= PRE_WIDE_COUNT && !isCenterBlack) markHard(0.55);

    if (isWideBlob && touchesEdge && !isCenterBlack) wideLoops++;
    else wideLoops = 0;

    if (armed && ms >= junctionCooldown && wideLoops >= JUNCTION_CONFIRM) {
      startJunction(ms);
      setMotors(JUNCTION_SPEED, JUNCTION_SPEED);
      currentBase = JUNCTION_SPEED;
      return;
    }
  }

  if (armed && isFinishPattern()) {
    setMotors(JUNCTION_SPEED, JUNCTION_SPEED, false);
    currentBase = JUNCTION_SPEED;
    markHard(0.5);
    if (!IGNORE_T_JUNCTION && prioDir() != 0) barPending = true;    // if it's a T / + (not finish) -> turn after it
    return;
  }

  runPID(ms);
}

void handleJunction(unsigned long ms) {
  setMotors(JUNCTION_SPEED, JUNCTION_SPEED);
  currentBase = JUNCTION_SPEED;

  if (lineFound) {
    if (mask & M_LEFT)  jHasL = true;
    if (mask & M_RIGHT) jHasR = true;
  }

  unsigned long el = ms - jStart;
  bool narrow = (!lineFound) || (activeCount <= ARM_COUNT);
  if ((el >= JUNCTION_MIN_MS && narrow) || el >= JUNCTION_MAX_MS) {
    finishJunction(ms);
  }
}

// GAP: line vanished while going (almost) straight -> keep driving STRAIGHT
// (both wheels equal, so heading is kept) for GAP_MS. Line found on the other
// side -> back to PID. Not found in time -> U-turn and return to the old line.
void handleGap(unsigned long ms) {
  if (lineFound) { mode = M_PID; markHard(0.6); return; }

  if (ms - lostSince < GAP_MS) {
    setMotors((int)(GAP_SPEED * (1.0f + gapK)), (int)(GAP_SPEED * (1.0f - gapK)));   // gapK 0 = straight
    currentBase = GAP_SPEED;
  } else {
    mode = M_UTURN;
    uStart = ms;
  }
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
    stopMotors();
    if (lineFound && (mask & M_CENTER) && activeCount <= CENTER_MAX_CNT) {
      mode = M_PID;
      wasLost = true;
      wideLoops = 0;
      currentBase = MIN_SPEED;
      markHard(0.5);
    } else {
      botStopped = true;                // bot stopped, line not found -> freeze timer
    }
    return;
  }

  if (t >= UTURN_MIN_MS && lineFound && (mask & M_CENTER) && activeCount <= CENTER_MAX_CNT) {
    mode = M_PID;
    backtracking = true;
    wasLost = true;
    wideLoops = 0;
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

  if (t > TURN_MAX_MS) {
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
      mode = M_PID;
      wasLost = true;
      wideLoops = 0;
      currentBase = MIN_SPEED;
      markHard(0.5);
      markCheckpoint(ms);
      return;
    }
  }

  int inner = -TURN_SPEED;                              // hard pivot
  if (turnSoft == 1)      inner = -TURN_SPEED / 2;      // soft corner turn (T-bar / T-end priority turn)
  else if (turnSoft == 2) inner =  TURN_SPEED / 3;      // soft arc (priority branch)
  if (turnDir < 0) setMotors(inner, TURN_SPEED);
  else             setMotors(TURN_SPEED, inner);
}

void resetRunState() {
  mode = M_PID;
  error = smoothError = previousError = 0;
  integral = derivative = correction = corrPrev = 0;
  hardness = 0;
  calmSince = 0; slowUntil = 0;
  lineFound = false; prevFound = false; wasLost = true;
  sharpMode = false; backtracking = false; armed = false;
  stubWide = false; stubDir = 0; lastStubDir = 0; lastStubMs = 0;
  lastDirection = 0; activeCount = 0; maxRun = 0; wideLoops = 0; mask = 0;
  lostSince = 0; junctionCooldown = 0;
  wideStart = 0; lastWideMs = 0;
  allBlackStart = 0;
  sp = 0; turnDir = 0; turnPhase = 0;
  currentBase = 0; curLeft = 0; curRight = 0;
  barPending = false;
  branchEdge = 0; branchCnt = 0; branchPending = false; branchDir = 0; branchMs = 0;
  invCnt = 0; invLastMs = 0; invZone = false;
  sbUntil = 0; sbCool = 0;
  gapK = 0; cornerBrakeUntil = 0; lastBarMs = 0;
  thickCand = 0; thickCnt = 0;
  straightSince = 0; straightLastMs = 0;
  turboOn = false; corrT = 0; lockSince = 0; forkNow = false; turnSoft = 0;
  setLineWidth(4);                       // normal line until a thick line is learned
}

// ---------------- Stopwatch display ----------------
void drawTimer(uint32_t elapsedMs, bool finished, bool lost = false) {
  uint32_t totalSec = elapsedMs / 1000;
  uint32_t mins = totalSec / 60;
  uint32_t secs = totalSec % 60;
  uint32_t cs   = (elapsedMs % 1000) / 10;      // centiseconds (00-99)

  char b[16];
  snprintf(b, sizeof(b), "%02lu:%02lu.%02lu",
           (unsigned long)mins, (unsigned long)secs, (unsigned long)cs);

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  if (lost)          oled.print("LINE LOST! Time stop");
  else if (finished) oled.print("FINISH! Track time");
  else               oled.print("RUNNING  (OK=stop)");
  oled.setTextSize(2);
  oled.setCursor(10, 28);
  oled.print(b);
  oled.setTextSize(1);
  oled.setCursor(0, 56);
  if (lost)          oled.print("OK = menu");
  else if (finished) oled.print("OK = menu");
  else               oled.print("min : sec . 1/100");
  oled.display();
}

// ---------------- Lap counter / best time (RAM only) ----------------
uint16_t lapCount = 0;
uint32_t lastLapMs = 0, prevLapMs = 0, bestLapMs = 0;

// ---------------- Run report (last run, RAM only) ----------------
struct RunStats {
  bool     valid;                       // a run has been done
  uint8_t  endReason;                   // 0 = stopped by OK, 1 = FINISH, 2 = line lost
  uint32_t timeMs;
  uint16_t gaps, gapsOk, corners, uturns, turns, wzones;
  float    maxErr;
  uint32_t loops, sumUs, maxUs, overruns;
  uint32_t turboMs;                     // time spent in turbo
  uint16_t turboExits;                  // how many times turbo was left
};
RunStats rs = {};

void fmtTime(uint32_t ms, char *b, size_t n) {          // "MM:SS.cc"
  uint32_t totalSec = ms / 1000;
  snprintf(b, n, "%02lu:%02lu.%02lu", (unsigned long)(totalSec / 60),
           (unsigned long)(totalSec % 60), (unsigned long)((ms % 1000) / 10));
}

void drawFinish(uint32_t finalMs, bool newBest) {
  char b[16];
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print("FINISH!  Lap "); oled.print(lapCount);
  fmtTime(finalMs, b, sizeof(b));
  oled.setTextSize(2);
  oled.setCursor(10, 12);
  oled.print(b);
  oled.setTextSize(1);
  fmtTime(bestLapMs, b, sizeof(b));
  oled.setCursor(0, 33);
  oled.print("Best "); oled.print(b);
  if (newBest) oled.print(" NEW!");
  if (lapCount > 1) {
    fmtTime(prevLapMs, b, sizeof(b));
    oled.setCursor(0, 43);
    oled.print("Prev "); oled.print(b);
  }
  oled.setCursor(0, 56); oled.print("OK = menu");
  oled.display();
}

// ---------------- Low battery question before RUN ----------------
// returns true = start anyway
bool batteryOkToRun() {
  if (!cfg.batOn) return true;
  updateBattery(true);
  if (!batValid || batPct >= cfg.batWarn) return true;
  char b[16], l[24];
  fmtBatV(b, sizeof(b));
  snprintf(l, sizeof(l), "%s  %d%%", b, batPct);
  message("LOW BATTERY!", l, 0);
  oled.setCursor(0, 44); oled.print("OK=run  other=cancel");
  oled.display();
  resyncButtons();
  while (true) {
    scanButtons();
    if (ev[B_OK]) { waitRelease(BTN_OK); resyncButtons(); return true; }
    if (ev[B_UP] || ev[B_LEFT] || ev[B_RIGHT] || ev[B_DOWN]) { resyncButtons(); return false; }
    delay(5);
  }
}

// ---------------- Run ----------------
void runRobot() {
  if (!calibrated) { message("Calibrate first!", "", 1000); return; }
  message("RUNNING", "OK = stop", 0);
  waitRelease(BTN_OK);
  delay(500);

  if (!batteryOkToRun()) return;                    // low battery warning (menu Extras)

  for (int s = cfg.startDelay; s > 0; s--) {         // start countdown (menu System > Start delay)
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    oled.setCursor(0, 0);  oled.print("Starting in...");
    oled.setCursor(0, 56); oled.print("OK = cancel");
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
  if (!findLine()) return;              // make sure bot is on the line first

  pwmScale = 1.0f;                      // battery compensation (menu Extras > Batt comp)
  if (cfg.batOn && cfg.batComp) {
    updateBattery(true);                // measured now, motors are still off
    if (batValid) pwmScale = constrain((cfg.batCells * 4.0f) / batV, 1.0f, 1.3f);
  }

  resetRunState();
  botStopped = false;                   // clear line-lost stop flag
  rs = RunStats();                      // new run report
  uint32_t lastLoopUs = micros();

  uint32_t runStartMs = millis();       // stopwatch start
  uint32_t lastTimerDraw = runStartMs;
  unsigned long tPrevMs = runStartMs;   // run report: turbo time
  bool tPrev = false;
  bool timerFrozen = false;             // true after bot stopped by losing the line
  uint32_t frozenMs = 0;                // time captured at that moment
  uint32_t pauseStartMs = 0;            // when the current pause began
  uint32_t pausedTotal = 0;             // total paused time (excluded from stopwatch)
  drawTimer(0, false);

  while (digitalRead(BTN_OK)) {         // OK = emergency stop
    uint32_t nowUs = micros();
    if (nowUs - lastLoopUs < LOOP_US) continue;
    lastLoopUs = nowUs;

    Mode prevMode = mode;                 // run report: mode changes
    bool prevInv = invZone;
    readLine();
    unsigned long ms = millis();
    sharpMode = false;

    checkFinish(ms);

    switch (mode) {
      case M_PID:      handlePID(ms);      break;
      case M_JUNCTION: handleJunction(ms); break;
      case M_GAP:      handleGap(ms);      break;
      case M_CORNER:   handleCorner(ms);   break;
      case M_UTURN:    handleUturn(ms);    break;
      case M_TURN:     handleTurn(ms);     break;
      case M_END:      break;
    }

    // ---- run report counters (only counting, nothing is changed) ----
    if (mode != prevMode) {
      if (mode == M_GAP)    rs.gaps++;
      if (mode == M_CORNER) rs.corners++;
      if (mode == M_UTURN)  rs.uturns++;
      if (mode == M_TURN)   rs.turns++;
      if (prevMode == M_GAP && mode == M_PID) rs.gapsOk++;
    }
    if (invZone && !prevInv) rs.wzones++;
    if (mode == M_PID && fabsf(smoothError) > rs.maxErr) rs.maxErr = fabsf(smoothError);
    bool tNow = (mode == M_PID && turboOn);          // run report: turbo time / exits
    if (tNow) rs.turboMs += ms - tPrevMs;
    if (tPrev && !tNow) rs.turboExits++;
    tPrev = tNow;
    tPrevMs = ms;

    // bot started moving again (placed on line by hand) -> resume from frozen time
    if (timerFrozen && mode != M_UTURN) {
      timerFrozen = false;
      botStopped = false;
      pausedTotal += ms - pauseStartMs;   // pause length is not counted
      lastTimerDraw = 0;                  // redraw "RUNNING" immediately
    }
    if (mode == M_END) break;

    // bot stopped because it lost the line -> freeze stopwatch right now
    if (botStopped && !timerFrozen) {
      timerFrozen = true;
      pauseStartMs = ms;
      frozenMs = ms - runStartMs - pausedTotal;
      drawTimer(frozenMs, false, true);
    }

    // update stopwatch rarely and only when calm (OLED redraw blocks the loop)
    if (cfg.liveTimer && !timerFrozen && ms - lastTimerDraw >= RUN_DISPLAY_MS &&
        mode == M_PID && hardness < 0.15f && fabsf(smoothError) < CURVE_START) {
      lastTimerDraw = ms;
      drawTimer(ms - runStartMs - pausedTotal, false);
    }

    uint32_t usedUs = micros() - nowUs;   // run report: work time of this loop
    rs.loops++;
    rs.sumUs += usedUs;
    if (usedUs > rs.maxUs) rs.maxUs = usedUs;
    if (usedUs > LOOP_US) rs.overruns++;
  }

  uint32_t finalMs = millis() - runStartMs - pausedTotal;   // final time
  bool finished = (mode == M_END);
  rs.valid = true;
  rs.timeMs = timerFrozen ? frozenMs : finalMs;
  rs.endReason = finished ? 1 : (timerFrozen ? 2 : 0);
  pwmScale = 1.0f;                                          // compensation only while running
  brakeMotors();

  if (finished) {
    lapCount++;                               // lap counter + best lap (RAM only)
    prevLapMs = lastLapMs;
    lastLapMs = finalMs;
    bool newBest = (bestLapMs == 0 || finalMs < bestLapMs);
    if (newBest) bestLapMs = finalMs;
    drawFinish(finalMs, newBest);             // freeze final time on screen
    delay(300);
    while (digitalRead(BTN_OK)) delay(10);    // wait for OK before going to menu
    waitRelease(BTN_OK);
    resyncButtons();                          // clear stale button state -> no double fire
  } else if (timerFrozen) {
    waitRelease(BTN_OK);                      // OK was pressed -> release first
    drawTimer(frozenMs, false, true);         // show the frozen (line-lost) time
    while (digitalRead(BTN_OK)) delay(10);    // wait for OK before going to menu
    waitRelease(BTN_OK);
    resyncButtons();                          // clear stale button state -> no double fire
  } else {
    waitRelease(BTN_OK);
    resyncButtons();                          // clear stale button state -> no double fire
  }
}

// ---------------- Menu (grouped sub-menus) ----------------
//  MAIN : RUN / Calibrate / Sensor view / 6 groups (>>) / SAVE
//  UP / DOWN   = move cursor (selected row is shown inverted)
//  RIGHT or OK = open a group (>>)
//  Inside a group:
//     LEFT / RIGHT = change the value by one step (hold = repeat)
//     OK on a number = big edit screen (LEFT/RIGHT = 1 step, UP/DOWN = 10 steps, OK = done)
//     OK on ON/OFF, LEFT/RIGHT ... = flip to the next choice
//     "< Back" (or LEFT on an action row) = back to the main menu
//  Presets > SAFE / NORMAL / FAST = sub-menu with the 7 stored values of that slot
//     (edit like any other number; "< Back" / LEFT on an action row = back to Presets)
//  Header shows the group name and position (3/7), a scroll bar is on the right.
enum ActId : uint8_t { ACT_NONE, ACT_RUN, ACT_CAL, ACT_VIEW, ACT_SAVE, ACT_BACK, ACT_MTEST, ACT_RESET, ACT_BAT, ACT_LAPS, ACT_REPORT,
                       ACT_LOAD0, ACT_LOAD1, ACT_LOAD2, ACT_STORE0, ACT_STORE1, ACT_STORE2 };
enum GroupId : uint8_t { G_MAIN, G_PID, G_SPEED, G_TURN, G_SENS, G_SPEC, G_SYS, G_EXT, G_TURBO, G_PRE,
                         G_PS0, G_PS1, G_PS2 };          // G_PS0..2 = SAFE / NORMAL / FAST editor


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

const Item mainItems[] = {
  IT_ACT("RUN",          ACT_RUN),
  IT_ACT("Calibrate",    ACT_CAL),
  IT_ACT("Sensor view",  ACT_VIEW),
  IT_SUB("Presets",      G_PRE),
  IT_SUB("PID tuning",   G_PID),
  IT_SUB("Speed",        G_SPEED),
  IT_SUB("Turbo/Lock",   G_TURBO),
  IT_SUB("Turns/corner", G_TURN),
  IT_SUB("Line sensor",  G_SENS),
  IT_SUB("Gap/T/Zone",   G_SPEC),
  IT_SUB("System",       G_SYS),
  IT_SUB("Extras",       G_EXT),
  IT_ACT("SAVE",         ACT_SAVE),
};

const Item pidItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_FLT("Kp",           kp,       0.005f, 0,     1,     3),
  IT_FLT("Ki",           ki,       0.001f, 0,     0.1f,  3),
  IT_FLT("Kd",           kd,       0.05f,  0,     5,     2),
  IT_INT("Deadband",     deadband, 25,     0,     1000,  ""),
  IT_FLT("Err filter",   errF,     0.05f,  0.05f, 1,     2),
  IT_FLT("D filter",     dF,       0.05f,  0.05f, 1,     2),
  IT_INT("Err limit",    rawErrLim, 100,   500,   3500,  ""),
  IT_FLT("Turbo Kp",     kpT,      0.002f, 0,     0.2f,  3),
  IT_FLT("Turbo Kd",     kdT,      0.05f,  0,     5,     2),
};

const Item speedItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_INT("Base speed",   base,     5,  40,  255, ""),
  IT_INT("Min speed",    minSpd,   5,  30,  255, ""),
  IT_INT("Max speed",    maxSpd,   5,  60,  255, ""),
  IT_INT("Accel step",   accel,    1,  1,   30,  ""),
  IT_INT("Decel step",   decel,    1,  1,   50,  ""),
  IT_INT("Wheel slew",   slew,     5,  5,   255, ""),
};

const Item turnItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_INT("Sharp err",    sharpErr,  50, 1500, 3500, ""),
  IT_INT("Sharp outer",  sharpOut,  5,  0,    255,  ""),
  IT_INT("Sharp inner",  sharpIn,   5,  -255, 0,    ""),
  IT_INT("Pivot fast",   pivotFast, 5,  0,    255,  ""),
  IT_INT("Pivot slow",   pivotSlow, 5,  -255, 255,  ""),
  IT_U16("Corner time",  cornerMs,  50, 200,  3000, "ms"),
  IT_INT("U-turn speed", uturnSpd,  5,  60,   255,  ""),
};

const Item sensItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_INT("Black level",  blackTh,   25, 200, 900,  ""),
  IT_BOOL("Invert",      invert),
  IT_BOOL("Reverse",     reverse),
  IT_U16("Finish time",  finishMs,  10, 30,  1000, "ms"),
  IT_CHO("Stop at end",  stopEnd,   1,  offOn),
  IT_U8 ("Full bar",     wideFull,  1,  12,  16,   ""),
  IT_U8 ("Finish cnt",   finishCnt, 1,  10,  16,   ""),
};

const Item specItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_U16("Gap time",     gapMs,       10, 50,  1000, "ms"),
  IT_INT("Gap speed",    gapSpd,      5,  60,  255,  ""),
  IT_CHO("T/branch",     jmode,       1,  jNames),
  IT_CHO("Priority",     priority,    2,  prioNames),
  IT_CHO("White zone",   invOn,       1,  offOn),
  IT_U8 ("WZ min black", invMinBlack, 1,  6,   15,   ""),
  IT_U16("WZ hold",      invHold,     25, 50,  1000, "ms"),
};

const Item sysItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_CHO("Motor L dir",  flipA,      1, dirNames),
  IT_CHO("Motor R dir",  flipB,      1, dirNames),
  IT_ACT("Motor test",   ACT_MTEST),
  IT_INT("Cal speed",    calSpd,     5, 50, 200, ""),
  IT_U8 ("Start delay",  startDelay, 1, 0,  5,   "s"),
  IT_CHO("Live timer",   liveTimer,  1, offOn),
  IT_ACT("Reset values", ACT_RESET),
};

const Item extItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_CHO("Smart brake",  sbOn,      1, offOn),
  IT_INT("Brake power",  sbPwr,     5, 20, 255, ""),
  IT_U16("Brake time",   sbMs,      5, 5,  100, "ms"),
  IT_INT("Brake drop",   sbDrop,    5, 10, 150, ""),
  IT_ACT("Lap stats",    ACT_LAPS),
  IT_ACT("Run report",   ACT_REPORT),
  IT_CHO("Battery",      batOn,     1, offOn),
  IT_U8 ("Cells (S)",    batCells,  1, 1,  4,   "S"),
  IT_FLT("Div ratio",    batRatio,  0.01f, 1, 10, 2),
  IT_INT("Warn below",   batWarn,   5, 0,  50,  "%"),
  IT_CHO("Batt comp",    batComp,   1, offOn),
  IT_ACT("Battery info", ACT_BAT),
};

const Item turboItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_CHO("Turbo",        tbOn,      1,  offOn),
  IT_INT("Turbo err",    tbErr,     25, 100, 800,  ""),
  IT_U16("Turbo time",   tbMs,      10, 50,  500,  "ms"),
  IT_INT("Turbo exit",   tbExit,    50, 200, 2500, ""),
  IT_U8 ("Base end",     baseEnd,   5,  5,   90,   "%"),
  IT_U8 ("Min start",    minStart,  5,  10,  100,  "%"),
  IT_INT("Lock jump",    lockJump,  100, 600, 3000, ""),
  IT_U16("Lock hold",    lockHold,  5,  0,   200,  "ms"),
  IT_INT("Fork slew",    forkSlew,  25, 50,  1000, ""),
};

const Item preItems[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_SUB("SAFE",         G_PS0),                // open: see / edit the SAFE values
  IT_SUB("NORMAL",       G_PS1),                // open: see / edit the NORMAL values
  IT_SUB("FAST",         G_PS2),                // open: see / edit the FAST values
  IT_ACT("Load SAFE",    ACT_LOAD0),
  IT_ACT("Load NORMAL",  ACT_LOAD1),
  IT_ACT("Load FAST",    ACT_LOAD2),
  IT_ACT("Store SAFE",   ACT_STORE0),
  IT_ACT("Store NORMAL", ACT_STORE1),
  IT_ACT("Store FAST",   ACT_STORE2),
};

// ---- preset editors: the 7 values stored in each slot (same ranges as the normal menus) ----
// (names carry the slot so the SAVE list is clear: "SAFE Max 200>210")
const Item ps0Items[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_INT("SAFE Max",     pre[0].maxS,  5,     60,  255, ""),
  IT_INT("SAFE Base",    pre[0].baseS, 5,     40,  255, ""),
  IT_INT("SAFE Min",     pre[0].minS,  5,     30,  255, ""),
  IT_FLT("SAFE Kp",      pre[0].kp,    0.005f, 0,  1,     3),
  IT_FLT("SAFE Kd",      pre[0].kd,    0.05f,  0,  5,     2),
  IT_FLT("SAFE TKp",     pre[0].kpT,   0.002f, 0,  0.2f,  3),
  IT_FLT("SAFE TKd",     pre[0].kdT,   0.05f,  0,  5,     2),
  IT_ACT("Load now",     ACT_LOAD0),
};

const Item ps1Items[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_INT("NORM Max",     pre[1].maxS,  5,     60,  255, ""),
  IT_INT("NORM Base",    pre[1].baseS, 5,     40,  255, ""),
  IT_INT("NORM Min",     pre[1].minS,  5,     30,  255, ""),
  IT_FLT("NORM Kp",      pre[1].kp,    0.005f, 0,  1,     3),
  IT_FLT("NORM Kd",      pre[1].kd,    0.05f,  0,  5,     2),
  IT_FLT("NORM TKp",     pre[1].kpT,   0.002f, 0,  0.2f,  3),
  IT_FLT("NORM TKd",     pre[1].kdT,   0.05f,  0,  5,     2),
  IT_ACT("Load now",     ACT_LOAD1),
};

const Item ps2Items[] = {
  IT_ACT("< Back",       ACT_BACK),
  IT_INT("FAST Max",     pre[2].maxS,  5,     60,  255, ""),
  IT_INT("FAST Base",    pre[2].baseS, 5,     40,  255, ""),
  IT_INT("FAST Min",     pre[2].minS,  5,     30,  255, ""),
  IT_FLT("FAST Kp",      pre[2].kp,    0.005f, 0,  1,     3),
  IT_FLT("FAST Kd",      pre[2].kd,    0.05f,  0,  5,     2),
  IT_FLT("FAST TKp",     pre[2].kpT,   0.002f, 0,  0.2f,  3),
  IT_FLT("FAST TKd",     pre[2].kdT,   0.05f,  0,  5,     2),
  IT_ACT("Load now",     ACT_LOAD2),
};

struct Menu { const char *title; const Item *items; uint8_t count; };
#define MENU_OF(t, a) {t, a, (uint8_t)(sizeof(a) / sizeof(a[0]))}
const Menu menus[] = {                    // order = GroupId
  MENU_OF("Venom LFR",           mainItems),
  MENU_OF("PID TUNING",          pidItems),
  MENU_OF("SPEED",               speedItems),
  MENU_OF("TURNS / CORNER",      turnItems),
  MENU_OF("LINE SENSOR",         sensItems),
  MENU_OF("GAP / T / ZONE",      specItems),
  MENU_OF("SYSTEM",              sysItems),
  MENU_OF("EXTRAS",              extItems),
  MENU_OF("TURBO / LOCK",        turboItems),
  MENU_OF("PRESETS",             preItems),
  MENU_OF("PRESET SAFE",         ps0Items),
  MENU_OF("PRESET NORMAL",       ps1Items),
  MENU_OF("PRESET FAST",         ps2Items),
};
const uint8_t MENU_COUNT = sizeof(menus) / sizeof(menus[0]);

int curMenu = 0;                         // 0 = main menu, else group
int sel = 0;                             // cursor row in the current menu
int menuTop = 0;                         // first visible row (scroll window)
int mainSel = 0;                         // main-menu cursor, restored on Back
int preSel = 1;                          // Presets-menu cursor, restored when leaving a preset editor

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
  if (cfg.tbExit < cfg.tbErr + 100) cfg.tbExit = cfg.tbErr + 100;               // exit must be above the straight limit
  if (cfg.minStart < cfg.baseEnd + 5) cfg.minStart = cfg.baseEnd + 5;           // Min start must be above Base end
  for (uint8_t i = 0; i < 3; i++) {                                             // same rule for the 3 preset slots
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
  if (it.labels) {                       // choices wrap around: OFF -> ON -> OFF ...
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
    if (it.id == ACT_CAL) oled.print(calibrated ? "done" : "needed");
    return;
  }
  float v = getVal(it);
  if (it.labels) { oled.print(it.labels[(int)v]); return; }
  if (it.kind == K_F) oled.print(v, it.dec);
  else                oled.print((long)lroundf(v));
  oled.print(it.unit);
}

// ---------------- Safe SAVE ----------------
// The flash write stalls the CPU for a long time. After saving we re-init the
// OLED and re-sync the buttons so UP / DOWN keep working.
void recoverDisplay() {
  oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
}

void resyncButtons() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < 5; i++) {
    ev[i] = false;
    prevDown[i] = !digitalRead(btnPins[i]);
    lastEdge[i] = now;
    nextFire[i] = now + 400;
  }
}

// ---------------- Save preview (list of what is being saved) ----------------
// On SAVE the robot shows every value that differs from what is stored in flash
// ("name  old>new"), plus "Calibration NEW" if the sensors were calibrated since the
// last save. UP / DOWN = scroll, OK = save, LEFT = cancel.
// savedCfg is only a RAM snapshot of the flash content -> the flash layout is NOT changed.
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
const int MAX_CHANGES = 96;              // was 64: the 3 preset editors add 21 more values
Change chg[MAX_CHANGES];
int nChg = 0;

void buildChanges() {
  nChg = 0;
  for (uint8_t m = 1; m < MENU_COUNT; m++) {
    for (uint8_t i = 0; i < menus[m].count; i++) {
      const Item &it = menus[m].items[i];
      if (!isValue(it)) continue;
      if (fabsf(getVal(it) - getValFrom(it, savedCfg)) > 0.0005f && nChg < MAX_CHANGES) {
        chg[nChg].m = m;
        chg[nChg].i = i;
        nChg++;
      }
    }
  }
}

// returns true = user pressed OK (go ahead and save), false = cancelled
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
        oled.print("SAVE");
        oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
        if (memcmp(cfg.pre, savedCfg.pre, sizeof(cfg.pre)) != 0) {
          oled.setCursor(0, 20); oled.print("Presets changed.");
          oled.setCursor(0, 32); oled.print("OK = save them");
        } else {
          oled.setCursor(0, 20); oled.print("No new changes.");
          oled.setCursor(0, 32); oled.print("Same as saved data.");
        }
      } else {
        char hb[24];
        snprintf(hb, sizeof(hb), "SAVING %d new", total);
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
          int maxName = (120 - 6 * vlen) / 6 - 1;      // keep a gap before the value
          if (maxName < 3) maxName = 3;
          if ((int)strlen(nm) > maxName) nm[maxName] = 0;
          oled.setCursor(0, y);                 oled.print(nm);
          oled.setCursor(120 - 6 * vlen, y);    oled.print(val);
        }
        if (total > rows) {                      // scroll bar
          int th = 45 * rows / total;
          int ty = 11 + (45 - th) * top / maxTop;
          oled.fillRect(126, ty, 2, th, SSD1306_WHITE);
        }
      }
      oled.setCursor(0, 56);
      oled.print(total > rows ? "^v scroll OK=save <" : "OK=save   <=cancel");
      oled.display();
    }
    delay(5);
  }
  waitRelease(BTN_OK);
  resyncButtons();
  return true;
}

void saveWithNotice() {
  if (!confirmSave()) {                     // list shown first: OK = save, LEFT = cancel
    message("Save cancelled", "", 800);
    resyncButtons();
    return;
  }
  message("Saving...", "Please wait", 0);   // shown BEFORE the flash write
  bool ok = saveAll();
  recoverDisplay();                         // OLED works again after flash stall
  if (ok) { savedCfg = cfg; calDirty = false; }   // flash now equals RAM -> next list starts empty
  if (ok) message("Customize data", "is saved!", 1500);
  else    message(USE_FLASH_SAVE ? "SAVE FAILED" : "Save disabled", saveErr, 2500);
  waitRelease(BTN_OK);                      // OK held = no repeated saves
  resyncButtons();                          // UP / DOWN work again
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
      oled.setCursor(0, 56); oled.print("</>:1 ^v:10 OK=done");
      oled.display();
    }
    delay(5);
  }
  waitRelease(BTN_OK);
  resyncButtons();
}

// ---------------- Motor test (System menu) ----------------
void motorTest() {
  waitRelease(BTN_OK);
  message("MOTOR TEST", "Lift the robot!", 0);
  oled.setCursor(0, 40); oled.print("OK=start other=back"); oled.display();
  resyncButtons();
  while (true) {
    scanButtons();
    if (ev[B_OK]) break;
    if (ev[B_UP] || ev[B_LEFT] || ev[B_RIGHT] || ev[B_DOWN]) { resyncButtons(); return; }
    delay(5);
  }
  waitRelease(BTN_OK);

  const char *stepName[4] = {"LEFT wheel fwd", "RIGHT wheel fwd", "BOTH fwd", "BOTH back"};
  const int spd[4][2] = {{120, 0}, {0, 120}, {120, 120}, {-120, -120}};
  digitalWrite(STBY, HIGH);
  for (uint8_t k = 0; k < 4; k++) {
    message("MOTOR TEST", stepName[k], 0);
    oled.setCursor(0, 40); oled.print("OK = stop"); oled.display();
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
  message("Wrong direction?", "Change Motor L/R dir", 1500);
  resyncButtons();
}

// ---------------- Reset values (System menu) ----------------
// Keeps Invert / Reverse / Motor dir (hardware + calibration). Calibration data is kept.
void resetValues() {
  waitRelease(BTN_OK);
  message("RESET all values?", "OK=yes  other=no", 0);
  resyncButtons();
  while (true) {
    scanButtons();
    if (ev[B_OK]) {
      bool inv = cfg.invert, rev = cfg.reverse;
      uint8_t fa = cfg.flipA, fb = cfg.flipB;
      uint8_t bc = cfg.batCells; float br = cfg.batRatio;     // battery wiring = hardware, keep it
      cfg = Settings();
      cfg.invert = inv; cfg.reverse = rev; cfg.flipA = fa; cfg.flipB = fb;
      cfg.batCells = bc; cfg.batRatio = br;
      waitRelease(BTN_OK);
      message("Defaults loaded", "SAVE to keep them", 1300);
      break;
    }
    if (ev[B_UP] || ev[B_LEFT] || ev[B_RIGHT] || ev[B_DOWN]) break;
    delay(5);
  }
  resyncButtons();
}

// ---------------- Battery info screen (Extras > Battery info) ----------------
// Live voltage. Compare with a multimeter and change the divider ratio until it matches.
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
      cfg.batOn = 1;                         // show the reading even if the monitor is switched OFF
      updateBattery(true);
      cfg.batOn = wasOn;
      char vb[16];
      fmtBatV(vb, sizeof(vb));
      oled.clearDisplay();
      oled.setTextColor(SSD1306_WHITE);
      oled.setTextSize(1);
      oled.setCursor(0, 0);  oled.print("BATTERY");
      oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
      oled.setTextSize(2);
      oled.setCursor(0, 14);
      if (batValid) { oled.print(vb); oled.print(" "); oled.print(batPct); oled.print("%"); }
      else          oled.print("NO BAT");
      oled.setTextSize(1);
      oled.setCursor(0, 34);
      if (batValid) { oled.print(cfg.batCells); oled.print("S Li-ion estimate"); }
      else          { oled.print("pin reads "); oled.print(vb); oled.print(" (check PB1)"); }
      oled.setCursor(0, 44); oled.print("Ratio "); oled.print(cfg.batRatio, 2);
      oled.setCursor(0, 56); oled.print("^v:.05 <>:.01 OK=back");
      oled.display();
    }
    delay(5);
  }
  waitRelease(BTN_OK);
  resyncButtons();
}

// ---------------- Lap stats screen (Extras > Lap stats) ----------------
void lapScreen() {
  waitRelease(BTN_OK);
  resyncButtons();
  bool redraw = true;
  while (true) {
    scanButtons();
    if (ev[B_OK]) break;
    if (ev[B_UP]) { lapCount = 0; lastLapMs = 0; prevLapMs = 0; bestLapMs = 0; redraw = true; }
    if (redraw) {
      redraw = false;
      char b[16];
      oled.clearDisplay();
      oled.setTextColor(SSD1306_WHITE);
      oled.setTextSize(1);
      oled.setCursor(0, 0);  oled.print("LAP STATS");
      oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
      oled.setCursor(0, 14); oled.print("Laps done: "); oled.print(lapCount);
      if (lapCount == 0) {
        oled.setCursor(0, 28); oled.print("No finished lap yet");
      } else {
        fmtTime(lastLapMs, b, sizeof(b));
        oled.setCursor(0, 26); oled.print("Last "); oled.print(b);
        fmtTime(bestLapMs, b, sizeof(b));
        oled.setCursor(0, 38); oled.print("Best "); oled.print(b);
      }
      oled.setCursor(0, 56); oled.print("UP=reset   OK=back");
      oled.display();
    }
    delay(5);
  }
  waitRelease(BTN_OK);
  resyncButtons();
}

// ---------------- Run report screen (Extras > Run report) ----------------
void reportScreen() {
  waitRelease(BTN_OK);
  char b[24], t[16];
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);  oled.print("RUN REPORT");
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
  if (!rs.valid) {
    oled.setCursor(0, 24); oled.print("No run yet");
  } else {
    const char *why[3] = {"STOPPED", "FINISH", "LOST"};
    fmtTime(rs.timeMs, t, sizeof(t));
    snprintf(b, sizeof(b), "%s %s", t, why[rs.endReason]);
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
  oled.setCursor(0, 57); oled.print("OK = back");
  oled.display();
  while (digitalRead(BTN_OK)) delay(10);
  waitRelease(BTN_OK);
  resyncButtons();
}

// ---------------- Presets (menu: Presets) ----------------
const char *const preNames[3] = {"SAFE", "NORMAL", "FAST"};

void loadPreset(uint8_t i) {                 // use the preset now (RAM). SAVE keeps it after power off.
  const Preset &p = cfg.pre[i];
  cfg.maxSpd = p.maxS; cfg.base = p.baseS; cfg.minSpd = p.minS;
  cfg.kp = p.kp; cfg.kd = p.kd; cfg.kpT = p.kpT; cfg.kdT = p.kdT;
  fixSpeeds();
  waitRelease(BTN_OK);
  message("Preset loaded:", preNames[i], 900);
  message("Ready - press RUN", "SAVE = keep it", 900);
}

void storePreset(uint8_t i) {                // remember the current values in this slot
  Preset &p = cfg.pre[i];
  p.maxS = cfg.maxSpd; p.baseS = cfg.base; p.minS = cfg.minSpd;
  p.kp = cfg.kp; p.kd = cfg.kd; p.kpT = cfg.kpT; p.kdT = cfg.kdT;
  waitRelease(BTN_OK);
  message("Preset stored:", preNames[i], 900);
  message("Press SAVE to", "write it to flash", 900);
}

// ---------------- Navigation ----------------
void enterGroup(uint8_t g) {
  if (curMenu == G_PRE) preSel = sel;    // opening SAFE / NORMAL / FAST from the Presets menu
  else                  mainSel = sel;
  curMenu = g;
  sel = 1;                               // first setting (row 0 = "< Back")
  menuTop = 0;
}

void backToMain() {
  curMenu = 0;
  sel = mainSel;
  menuTop = 0;
}

void goBack() {                          // preset editor -> Presets menu, any other group -> main menu
  if (curMenu >= G_PS0) {
    curMenu = G_PRE;
    sel = preSel;
    menuTop = 0;
  } else {
    backToMain();
  }
}

void doAction(uint8_t id) {
  switch (id) {
    case ACT_RUN:
#if AUTO_CAL_ON_RUN
      if (calibrateAndConfirm()) runRobot();
#else
      if (!calibrated) { if (calibrateAndConfirm()) runRobot(); }   // first time: calibrate
      else runRobot();                                              // already calibrated: run directly
#endif
      break;
    case ACT_CAL:   calibrateOnly();  break;                        // calibrate, then back to menu
    case ACT_VIEW:  viewSensors();    break;
    case ACT_SAVE:  saveWithNotice(); break;
    case ACT_BACK:  waitRelease(BTN_OK); goBack(); break;
    case ACT_MTEST: motorTest();      break;
    case ACT_RESET: resetValues();    break;
    case ACT_BAT:   batteryScreen();  break;
    case ACT_LAPS:  lapScreen();      break;
    case ACT_REPORT: reportScreen();  break;
    case ACT_LOAD0: case ACT_LOAD1: case ACT_LOAD2:    loadPreset(id - ACT_LOAD0);   break;
    case ACT_STORE0: case ACT_STORE1: case ACT_STORE2: storePreset(id - ACT_STORE0); break;
  }
  resyncButtons();
}

void drawMenu() {
  const uint8_t rows = 6;
  const Menu &mn = menus[curMenu];

  // scroll window follows the cursor in BOTH directions
  if (sel < menuTop)         menuTop = sel;
  if (sel >= menuTop + rows) menuTop = sel - rows + 1;
  int maxTop = (mn.count > rows) ? mn.count - rows : 0;
  menuTop = constrain(menuTop, 0, maxTop);

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);
  oled.print(mn.title);
  if (curMenu != 0) {                    // position "3/7" on the right
    char b[8];
    snprintf(b, sizeof(b), "%d/%d", sel + 1, mn.count);
    oled.setCursor(128 - 6 * strlen(b), 0);
    oled.print(b);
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
    oled.setCursor(2, y);  oled.print(it.name);
    oled.setCursor(80, y); printVal(it);
  }
  oled.setTextColor(SSD1306_WHITE);

  if (mn.count > rows) {                 // scroll bar
    int th = 53 * rows / mn.count;
    int ty = 11 + (53 - th) * menuTop / maxTop;
    oled.fillRect(126, ty, 2, th, SSD1306_WHITE);
  }
  oled.display();
}

// ---------------- Setup / loop ----------------
void setup() {
  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, LOW);
  analogWriteFrequency(20000);                          // delete this line if it errors
  analogWrite(PWMA, 0); analogWrite(PWMB, 0);

  for (uint8_t i = 0; i < 5; i++) pinMode(btnPins[i], INPUT_PULLUP);

  pinMode(MUX_S0, OUTPUT); pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT); pinMode(MUX_S3, OUTPUT);
  pinMode(MUX_SIG, INPUT_ANALOG);
  pinMode(BAT_PIN, INPUT_ANALOG);
  analogReadResolution(12);
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { minV[i] = 0; maxV[i] = 4095; }

  // sensor weights: -3500 .. +3500 (same scale as ESP32)
  for (uint8_t i = 0; i < NUM_SENSORS; i++) weights[i] = ((float)i - (NUM_SENSORS - 1) / 2.0f) * STEP;

  Wire.setSDA(I2C_SDA);
  Wire.setSCL(I2C_SCL);
  Wire.begin();
  Wire.setClock(400000);
  oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);

  if (loadAll()) message("Venom LFR", "Settings loaded", 800);
  else           message("Venom LFR", "Calibrate first", 800);

  updateBattery(true);                                  // first battery reading (used by Extras / low-battery check)
}

void loop() {
  static bool dirty = true;
  static uint32_t lastBat = 0;
  scanButtons();

  if (cfg.batOn && millis() - lastBat > 1000) {         // refresh battery reading once a second
    lastBat = millis();
    updateBattery(false);                               // (not shown in the menu header any more)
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
    if (isValue(it))       stepItem(it, -1);          // value -
    else if (curMenu != 0) goBack();                  // LEFT on an action row = back
    dirty = true;
  } else if (ev[B_OK]) {
    if (it.kind == K_SUB)      { waitRelease(BTN_OK); enterGroup(it.id); resyncButtons(); }
    else if (it.kind == K_ACT) doAction(it.id);
    else if (it.labels)        stepItem(it, +1);      // ON/OFF, LEFT/RIGHT ... flip
    else                       editValue(it);         // number -> big edit screen
    dirty = true;
  }
  if (dirty) { drawMenu(); dirty = false; }
  delay(5);
}
