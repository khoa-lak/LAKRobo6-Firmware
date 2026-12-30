#include "protocol_parser.h"
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "board_config.h"
#include "hal/hal_mcu.h"
#include "config_store/config_store.h"
#include "motion/motion_engine.h"
#include "homing/homing_controller.h"
#include "safety/safety_manager.h"
#include "gripper/gripper_servo.h"

static char s_rxBuf[RX_BUFFER_SIZE];
static uint16_t s_rxLen = 0;
static bool s_rxOverflow = false;
static bool s_relativeMode = false; // G90 = absolute (false), G91 = relative (true)
static float s_defaultFeedPct = SPEED_FEED_DEFAULT_PCT;

// 1-slot deferred move buffer when the 15-block lookahead ring buffer is full (GRBL-style flow control)
static bool s_hasDeferredMove = false;
static float s_deferredTarget[NUM_AXES] = {0};
static float s_deferredSpeedPct = SPEED_FEED_DEFAULT_PCT;

void protocolInit() {
  s_rxLen = 0;
  s_rxOverflow = false;
  s_relativeMode = false;
  s_hasDeferredMove = false;
  s_defaultFeedPct = SPEED_FEED_DEFAULT_PCT;
}

void protocolUpdate(Print &out) {
  if (!s_hasDeferredMove) return;
  RobotState st = safetyGetState();
  if (st == STATE_ESTOP || st == STATE_FAULT) {
    s_hasDeferredMove = false;
    return;
  }
  if (!motionIsQueueFull()) {
    s_hasDeferredMove = false;
    bool moved = false;
    motionStartCoordinatedDeg(s_deferredTarget, s_deferredSpeedPct, moved);
    out.println("OK");
  }
}

static char *trimInPlace(char *s) {
  while (*s && isspace((unsigned char)*s)) s++;
  size_t len = strlen(s);
  while (len > 0 && isspace((unsigned char)s[len - 1])) {
    s[--len] = '\0';
  }
  return s;
}

static bool parseKeyFloat(const char *line, const char *key, float &outVal) {
  const char *p = strstr(line, key);
  if (!p) return false;
  p += strlen(key);
  char *endPtr = nullptr;
  float v = strtof(p, &endPtr);
  if (endPtr == p || !isfinite(v)) return false;
  outVal = v;
  return true;
}

static int parseCsvFloats(const char *str, float *outArr, int maxCount) {
  int count = 0;
  const char *p = str;
  while (*p && count < maxCount) {
    char *endPtr = nullptr;
    float v = strtof(p, &endPtr);
    if (endPtr == p || !isfinite(v)) break;
    outArr[count++] = v;
    p = endPtr;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == ',') {
      p++;
    } else {
      break;
    }
  }
  return count;
}

static int parseCsvInts(const char *str, long *outArr, int maxCount) {
  int count = 0;
  const char *p = str;
  while (*p && count < maxCount) {
    char *endPtr = nullptr;
    long v = strtol(p, &endPtr, 10);
    if (endPtr == p) break;
    outArr[count++] = v;
    p = endPtr;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == ',') {
      p++;
    } else {
      break;
    }
  }
  return count;
}

void protocolReportStatus(Print &out) {
  out.print("POS:");
  for (int i = 0; i < NUM_AXES; i++) {
    out.print(" J");
    out.print(i + 1);
    out.print('=');
    out.print(motionGetCurrentDeg(i), 2);
  }
  out.print(" | SENS:");
  for (int i = 0; i < NUM_AXES; i++) {
    out.print(" S");
    out.print(i + 1);
    out.print('=');
    out.print(safetyIsLimitTriggered(i) ? 1 : 0);
  }
  out.print(" | EN=");
  out.print(motionAreMotorsEnabled() ? 1 : 0);
  out.print(" | STATE=");
  out.print(safetyGetStateName(safetyGetState()));
  out.print(" | HOMED=0x");
  out.print(safetyGetHomedMask(), HEX);
  out.print(" | GRIP=");
  out.print(gripperGetCurrentMm(), 1);
  if (safetyGetError() != ERR_NONE) {
    out.print(" | ERR=");
    out.print(safetyGetErrorName(safetyGetError()));
    if (safetyGetErrorAxis() >= 0) {
      out.print("_J");
      out.print(safetyGetErrorAxis() + 1);
    }
  }
  out.println();
}

void protocolReportInfo(Print &out) {
  out.print("FIRMWARE_NAME:");
  out.print(FW_NAME);
  out.print(" VERSION:");
  out.print(FW_VERSION);
  out.print(" PROTOCOL:");
  out.print(PROTOCOL_VERSION);
  out.print(" BOARD:");
  out.print(LAK_BOARD_NAME);
  out.print(" MCU_FAMILY:");
  out.print(MCU_FAMILY_STR);
  out.print(" CPU_HZ:");
  out.print(halGetSysClockHz());
  out.print(" FPU:");
  out.print(BOARD_HAS_FPU);
  out.print(" AXES:");
  out.print(NUM_AXES);
  out.print(" STEP_TIMER_HZ:");
  out.print(STEP_TIMER_HZ);
  out.print(" HSE_OK:");
  out.println(halIsHseClockOk() ? 1 : 0);
}

static void reportEndstops(Print &out) {
  out.print("ENDSTOPS:");
  for (int i = 0; i < NUM_AXES; i++) {
    out.print(" J");
    out.print(i + 1);
    out.print('=');
    out.print(safetyIsLimitTriggered(i) ? "TRIGGERED" : "OPEN");
  }
  out.println();
}

static void reportConfig(Print &out) {
  out.print("CFG:STEPS=");
  for (int i = 0; i < NUM_AXES; i++) {
    if (i) out.print(',');
    out.print(g_config.stepsPerDeg[i], 4);
  }
  out.print("\nCFG:SPEED=");
  for (int i = 0; i < NUM_AXES; i++) {
    if (i) out.print(',');
    out.print(g_config.axisMaxSpeed[i], 1);
  }
  out.print("\nCFG:ACCEL=");
  out.print(g_config.motorAccel, 1);
  out.print(',');
  out.println(g_config.maxStepsLimit, 1);
  out.print("CFG:DIR=");
  for (int i = 0; i < NUM_AXES; i++) {
    if (i) out.print(',');
    out.print(g_config.dirInvert[i]);
  }
  out.print("\nCFG:LIMINV=");
  for (int i = 0; i < NUM_AXES; i++) {
    if (i) out.print(',');
    out.print(g_config.limitInvert[i]);
  }
  out.print("\nCFG:HDIR=");
  for (int i = 0; i < NUM_AXES; i++) {
    if (i) out.print(',');
    out.print(g_config.homeDir[i]);
  }
  out.print("\nCFG:HORDER=");
  for (int i = 0; i < NUM_AXES; i++) {
    if (i) out.print(',');
    out.print(g_config.homeOrder[i] + 1);
  }
  out.print("\nCFG:LIMITS=");
  for (int i = 0; i < NUM_AXES; i++) {
    if (i) out.print(',');
    out.print(g_config.jointMinDeg[i], 1);
    out.print(',');
    out.print(g_config.jointMaxDeg[i], 1);
  }
  out.print("\nCFG:LEVEL=");
  out.print(g_config.enActiveLevel == HIGH ? 1 : 0);
  out.print(',');
  out.println(g_config.limitActiveState == HIGH ? 1 : 0);
  out.print("CFG:HOME=");
  for (int i = 0; i < NUM_AXES; i++) {
    if (i) out.print(',');
    out.print(g_config.homeBackoffDeg[i], 2);
  }
  out.print(',');
  out.print(g_config.homeBackoffTimeoutMs);
  out.print(',');
  out.println(g_config.homeSpeedPct, 1);
  out.print("CFG:SAFETY=HLIM:");
  out.print(g_config.hardLimitsEnabled);
  out.print(",REQHOME:");
  out.print(g_config.requireHome);
  out.print(",WDG_MS:");
  out.println(g_config.commTimeoutMs);
  out.print("CFG:GRIP=");
  out.print(g_config.gripperCloseUs);
  out.print(',');
  out.print(g_config.gripperOpenUs);
  out.print(',');
  out.print(g_config.gripperMaxMm, 1);
  out.print(',');
  out.print(g_config.gripperLinkageMode);
  out.print(',');
  out.println(g_config.gripperMidUs);
  out.println("OK:CFG_SHOW");
}

static bool checkCanMove(Print &out) {
  RobotState st = safetyGetState();
  if (st == STATE_ESTOP) {
    out.println("ERR:ESTOP_ACTIVE_SEND_M999");
    return false;
  }
  if (st == STATE_FAULT) {
    out.println("ERR:FAULT_ACTIVE_SEND_M999");
    return false;
  }
  if (st == STATE_HOMING || homingIsActive()) {
    out.println("ERR:BUSY_HOMING");
    return false;
  }
  if (g_config.requireHome && !safetyIsAllHomed()) {
    out.println("ERR:NOT_HOMED_SEND_G28");
    return false;
  }
  return true;
}

static void handleConfigCommand(const char *arg, Print &out) {
  if (strncmp(arg, "STEPS,", 6) == 0) {
    float vals[NUM_AXES];
    int n = parseCsvFloats(arg + 6, vals, NUM_AXES);
    if (n <= 0) { out.println("ERR:BAD_ARGS"); return; }
    for (int i = 0; i < n; i++) {
      if (vals[i] > 0.01f && vals[i] < 100000.0f) g_config.stepsPerDeg[i] = vals[i];
    }
    out.println("OK:CFG_STEPS");
  } else if (strncmp(arg, "DIR,", 4) == 0) {
    long vals[NUM_AXES];
    int n = parseCsvInts(arg + 4, vals, NUM_AXES);
    if (n <= 0) { out.println("ERR:BAD_ARGS"); return; }
    for (int i = 0; i < n; i++) g_config.dirInvert[i] = (vals[i] != 0) ? 1 : 0;
    motionApplyPolarityConfig();
    out.println("OK:CFG_DIR");
  } else if (strncmp(arg, "LIMINV,", 7) == 0) {
    long vals[NUM_AXES];
    int n = parseCsvInts(arg + 7, vals, NUM_AXES);
    if (n <= 0) { out.println("ERR:BAD_ARGS"); return; }
    for (int i = 0; i < n; i++) g_config.limitInvert[i] = (vals[i] != 0) ? 1 : 0;
    out.println("OK:CFG_LIMINV");
  } else if (strncmp(arg, "HDIR,", 5) == 0) {
    long vals[NUM_AXES];
    int n = parseCsvInts(arg + 5, vals, NUM_AXES);
    if (n <= 0) { out.println("ERR:BAD_ARGS"); return; }
    for (int i = 0; i < n; i++) g_config.homeDir[i] = (vals[i] >= 0) ? 1 : -1;
    out.println("OK:CFG_HDIR");
  } else if (strncmp(arg, "LEVEL,", 6) == 0) {
    long vals[2];
    if (parseCsvInts(arg + 6, vals, 2) < 2) { out.println("ERR:BAD_ARGS"); return; }
    g_config.enActiveLevel = (vals[0] != 0) ? HIGH : LOW;
    g_config.limitActiveState = (vals[1] != 0) ? HIGH : LOW;
    motionApplyPolarityConfig();
    out.println("OK:CFG_LEVEL");
  } else if (strncmp(arg, "ACCEL,", 6) == 0) {
    float vals[2];
    int n = parseCsvFloats(arg + 6, vals, 2);
    if (n < 2) { out.println("ERR:BAD_ARGS"); return; }
    if (vals[0] >= 50.0f && vals[0] <= 500000.0f) {
      g_config.motorAccel = vals[0];
      for (int i = 0; i < NUM_AXES; i++) g_config.axisAccel[i] = vals[0];
    }
    if (vals[1] >= 100.0f && vals[1] <= (float)(STEP_TIMER_HZ - 1000UL)) {
      g_config.maxStepsLimit = vals[1];
    }
    out.println("OK:CFG_ACCEL");
  } else if (strncmp(arg, "HOME6,", 6) == 0) {
    float vals[NUM_AXES + 2] = {0};
    int n = parseCsvFloats(arg + 6, vals, NUM_AXES + 2);
    if (n < NUM_AXES) { out.println("ERR:BAD_ARGS"); return; }
    for (int i = 0; i < NUM_AXES; i++) {
      g_config.homeBackoffDeg[i] = constrain(vals[i], -120.0f, 120.0f);
    }
    if (n >= NUM_AXES + 1) {
      g_config.homeBackoffTimeoutMs = (uint32_t)constrain((long)vals[NUM_AXES], 500L, 30000L);
    }
    if (n >= NUM_AXES + 2) {
      g_config.homeSpeedPct = constrain(vals[NUM_AXES + 1], SPEED_FEED_MIN_PCT, 100.0f);
    }
    out.println("OK:CFG_HOME6");
  } else if (strncmp(arg, "HOME,", 5) == 0) {
    float vals[3];
    int n = parseCsvFloats(arg + 5, vals, 3);
    if (n < 2) { out.println("ERR:BAD_ARGS"); return; }
    float degVal = constrain(vals[0], -120.0f, 120.0f);
    for (int i = 0; i < NUM_AXES; i++) g_config.homeBackoffDeg[i] = degVal;
    g_config.homeBackoffTimeoutMs = (uint32_t)constrain((long)vals[1], 500L, 30000L);
    if (n >= 3) {
      g_config.homeSpeedPct = constrain(vals[2], SPEED_FEED_MIN_PCT, 100.0f);
    }
    out.println("OK:CFG_HOME");
  } else if (strncmp(arg, "SPEED,", 6) == 0) {
    float vals[NUM_AXES];
    int n = parseCsvFloats(arg + 6, vals, NUM_AXES);
    if (n <= 0) { out.println("ERR:BAD_ARGS"); return; }
    for (int i = 0; i < n; i++) {
      if (vals[i] >= 50.0f && vals[i] <= (float)(STEP_TIMER_HZ - 1000UL)) {
        g_config.axisMaxSpeed[i] = vals[i];
      }
    }
    out.println("OK:CFG_SPEED");
  } else if (strncmp(arg, "LIMITS,", 7) == 0) {
    float vals[NUM_AXES * 2];
    if (parseCsvFloats(arg + 7, vals, NUM_AXES * 2) < NUM_AXES * 2) {
      out.println("ERR:BAD_ARGS");
      return;
    }
    for (int i = 0; i < NUM_AXES; i++) {
      if (vals[i * 2] < vals[i * 2 + 1]) {
        g_config.jointMinDeg[i] = vals[i * 2];
        g_config.jointMaxDeg[i] = vals[i * 2 + 1];
      }
    }
    out.println("OK:CFG_LIMITS");
  } else if (strncmp(arg, "HORDER,", 7) == 0) {
    long vals[NUM_AXES];
    if (parseCsvInts(arg + 7, vals, NUM_AXES) < NUM_AXES) {
      out.println("ERR:BAD_ARGS");
      return;
    }
    bool used[NUM_AXES] = {false};
    uint8_t parsed[NUM_AXES];
    for (int i = 0; i < NUM_AXES; i++) {
      if (vals[i] < 1 || vals[i] > NUM_AXES || used[vals[i] - 1]) {
        out.println("ERR:BAD_ARGS");
        return;
      }
      used[vals[i] - 1] = true;
      parsed[i] = (uint8_t)(vals[i] - 1);
    }
    for (int i = 0; i < NUM_AXES; i++) g_config.homeOrder[i] = parsed[i];
    out.println("OK:CFG_HORDER");
  } else if (strncmp(arg, "HLIM,", 5) == 0) {
    g_config.hardLimitsEnabled = (strtol(arg + 5, nullptr, 10) != 0) ? 1 : 0;
    out.println("OK:CFG_HLIM");
  } else if (strncmp(arg, "REQHOME,", 8) == 0) {
    g_config.requireHome = (strtol(arg + 8, nullptr, 10) != 0) ? 1 : 0;
    out.println("OK:CFG_REQHOME");
  } else if (strncmp(arg, "WDG,", 4) == 0) {
    long ms = strtol(arg + 4, nullptr, 10);
    g_config.commTimeoutMs = (ms > 0) ? (uint32_t)constrain(ms, 200L, 60000L) : 0UL;
    out.println("OK:CFG_WDG");
  } else if (strncmp(arg, "GRIP,", 5) == 0) {
    float vals[5] = {0, 0, 0, 0, 0};
    int n = parseCsvFloats(arg + 5, vals, 5);
    if (n < 2) { out.println("ERR:BAD_ARGS"); return; }
    g_config.gripperCloseUs = (uint16_t)constrain((long)lroundf(vals[0]), (long)GRIPPER_MIN_PULSE_US, (long)GRIPPER_MAX_PULSE_US);
    g_config.gripperOpenUs  = (uint16_t)constrain((long)lroundf(vals[1]), (long)GRIPPER_MIN_PULSE_US, (long)GRIPPER_MAX_PULSE_US);
    if (n >= 3 && vals[2] >= 1.0f && vals[2] <= 300.0f) {
      g_config.gripperMaxMm = vals[2];
    }
    if (n >= 4) {
      long m = lroundf(vals[3]);
      if (m >= 0 && m <= 3) g_config.gripperLinkageMode = (uint8_t)m;
    }
    if (n >= 5 && vals[4] >= (float)GRIPPER_MIN_PULSE_US && vals[4] <= (float)GRIPPER_MAX_PULSE_US) {
      g_config.gripperMidUs = (uint16_t)lroundf(vals[4]);
    }
    gripperApplyConfig();
    out.println("OK:CFG_GRIP");
  } else if (strcmp(arg, "SHOW") == 0) {
    reportConfig(out);
  } else if (strcmp(arg, "SAVE") == 0) {
    if (motionIsBusy() || homingIsActive()) {
      out.println("ERR:BUSY");
      return;
    }
    out.println(configSaveToFlash() ? "OK:CFG_SAVED" : "ERR:FLASH_WRITE_FAILED");
  } else if (strcmp(arg, "LOAD") == 0) {
    if (motionIsBusy() || homingIsActive()) {
      out.println("ERR:BUSY");
      return;
    }
    bool ok = configLoadFromFlash();
    motionApplyPolarityConfig();
    gripperApplyConfig();
    out.println(ok ? "OK:CFG_LOADED" : "WARN:CFG_DEFAULTS_LOADED");
  } else if (strcmp(arg, "RESET") == 0) {
    if (motionIsBusy() || homingIsActive()) {
      out.println("ERR:BUSY");
      return;
    }
    configResetToDefaults();
    motionApplyPolarityConfig();
    gripperApplyConfig();
    out.println("OK:CFG_RESET");
  } else {
    out.print("ERR:UNKNOWN_CFG:");
    out.println(arg);
  }
}

void protocolHandleLine(char *line, Print &out) {
  safetyResetCommTimer();

  // Strip inline comments starting with ';'
  char *semi = strchr(line, ';');
  if (semi) *semi = '\0';

  line = trimInPlace(line);
  if (line[0] == '\0') return;

  // 1. Emergency stop always executes immediately (highest priority)
  if (strcmp(line, "M112") == 0) {
    s_hasDeferredMove = false;
    homingCancel();
    gripperRelease();
    safetyTriggerEstop(ERR_ESTOP_SW);
    safetyConsumePendingEvents(out);
    return;
  }

  // 2. Runtime & persistent configuration commands ($CFG,...)
  if (strncmp(line, "$CFG,", 5) == 0) {
    handleConfigCommand(line + 5, out);
    return;
  }

  // 2a. Futaba S3003 Servo Gripper on PE12:
  //     $GRIP,<mm>[,<dwell_ms>]  -> set jaw opening 0..60mm (with optional non-blocking settle wait)
  //     $GRIP,US,<pulse_us>      -> direct microsecond test pulse (400..2600 us) for calibration
  //     $GRIP,OFF                -> release PWM on PE12 (relax servo)
  if (strncmp(line, "$GRIP,", 6) == 0) {
    const char *gArg = line + 6;
    if (strcmp(gArg, "OFF") == 0) {
      gripperRelease();
      out.println("OK:GRIP_OFF");
      return;
    }
    if (strncmp(gArg, "US,", 3) == 0) {
      long us = strtol(gArg + 3, nullptr, 10);
      if (us < GRIPPER_MIN_PULSE_US || us > GRIPPER_MAX_PULSE_US) {
        out.println("ERR:BAD_ARGS");
        return;
      }
      gripperSetPulseUs((uint16_t)us, false);
      out.print("OK:GRIP_US,");
      out.println(gripperGetTargetPulseUs());
      return;
    }
    float gVals[2] = {0.0f, 0.0f};
    int gn = parseCsvFloats(gArg, gVals, 2);
    if (gn < 1) {
      out.println("ERR:BAD_ARGS");
      return;
    }
    gripperSetMm(gVals[0]);
    if (gn >= 2 && gVals[1] >= 1.0f) {
      safetyStartDwell((uint32_t)constrain((long)lroundf(gVals[1]), 1L, 60000L));
    }
    out.print("OK:GRIP,");
    out.print(gripperGetCurrentMm(), 1);
    out.print(',');
    out.println(gripperGetTargetPulseUs());
    return;
  }

  // 2b. Digital IO / Legacy Gripper command: $IO,<pin>,<val> (val=1 -> CLOSE 0mm, val=0 -> OPEN maxMm)
  if (strncmp(line, "$IO,", 4) == 0) {
    long vals[2] = {1, 0};
    if (parseCsvInts(line + 4, vals, 2) < 2) {
      out.println("ERR:BAD_ARGS");
      return;
    }
    gripperSetMm(vals[1] != 0 ? 0.0f : g_config.gripperMaxMm);
    out.print("OK:IO,");
    out.print(vals[0]);
    out.print(',');
    out.println(vals[1] != 0 ? 1 : 0);
    return;
  }

  // 3. Direct coordinated joint stream: $MJ,j1,j2,j3,j4,j5,j6[,speed]
  // Enqueues into 16-block lookahead velocity-blending ring buffer!
  if (strncmp(line, "$MJ,", 4) == 0) {
    if (!checkCanMove(out)) return;
    float vals[7] = {0, 0, 0, 0, 0, 0, s_defaultFeedPct};
    int n = parseCsvFloats(line + 4, vals, 7);
    if (n < NUM_AXES) {
      out.println("ERR:BAD_ARGS");
      return;
    }
    float target[NUM_AXES];
    for (int i = 0; i < NUM_AXES; i++) {
      target[i] = s_relativeMode ? (motionGetPlannedDeg(i) + vals[i]) : vals[i];
    }
    float speedPct = (n >= 7) ? vals[6] : s_defaultFeedPct;
    if (!motionIsQueueFull()) {
      bool moved = false;
      motionStartCoordinatedDeg(target, speedPct, moved);
      out.println("OK");
    } else {
      for (int i = 0; i < NUM_AXES; i++) s_deferredTarget[i] = target[i];
      s_deferredSpeedPct = speedPct;
      s_hasDeferredMove = true;
    }
    return;
  }

  // 4. Non-blocking dwell: $DWELL,<ms> or G4 P<ms>
  if (strncmp(line, "$DWELL,", 7) == 0) {
    long ms = strtol(line + 7, nullptr, 10);
    if (ms > 0) safetyStartDwell((uint32_t)ms);
    out.println("OK");
    return;
  }
  if (strncmp(line, "G4 ", 3) == 0 || strcmp(line, "G4") == 0) {
    float p = 0.0f;
    if (parseKeyFloat(line, "P", p) && p > 0.0f) {
      safetyStartDwell((uint32_t)p);
    }
    out.println("OK");
    return;
  }

  // 5. G0 Joint move: G0 J1=... J2=... ... F...
  if (strncmp(line, "G0 ", 3) == 0) {
    if (!checkCanMove(out)) return;
    float target[NUM_AXES];
    bool hasAnyAxis = false;
    for (int i = 0; i < NUM_AXES; i++) {
      char key[4] = { 'J', (char)('1' + i), '=', '\0' };
      float v = 0.0f;
      if (parseKeyFloat(line, key, v)) {
        hasAnyAxis = true;
        target[i] = s_relativeMode ? (motionGetPlannedDeg(i) + v) : v;
      } else {
        target[i] = motionGetPlannedDeg(i);
      }
    }
    if (!hasAnyAxis) {
      out.println("ERR:BAD_ARGS");
      return;
    }
    float speedPct = s_defaultFeedPct;
    parseKeyFloat(line, "F", speedPct);
    if (!motionIsQueueFull()) {
      bool moved = false;
      motionStartCoordinatedDeg(target, speedPct, moved);
      out.println("OK");
    } else {
      for (int i = 0; i < NUM_AXES; i++) s_deferredTarget[i] = target[i];
      s_deferredSpeedPct = speedPct;
      s_hasDeferredMove = true;
    }
    return;
  }

  // 5b. Standalone feedrate command: F<speed>
  if (line[0] == 'F' && (isdigit((unsigned char)line[1]) || line[1] == '.' || line[1] == '-')) {
    char *endPtr = nullptr;
    float f = strtof(line + 1, &endPtr);
    if (endPtr == line + 1 || !isfinite(f)) {
      out.println("ERR:BAD_ARGS");
      return;
    }
    s_defaultFeedPct = constrain(f, SPEED_FEED_MIN_PCT, SPEED_FEED_MAX_PCT);
    out.println("OK");
    return;
  }

  // 6. Standard G/M commands
  if (strcmp(line, "G28") == 0 || strncmp(line, "G28 ", 4) == 0) {
    float speedPct = SPEED_FEED_DEFAULT_PCT;
    parseKeyFloat(line, "F", speedPct);
    homingStart(speedPct, out);
  } else if (strcmp(line, "M114") == 0 || strcmp(line, "STATUS") == 0 || strcmp(line, "S") == 0) {
    protocolReportStatus(out);
  } else if (strcmp(line, "M115") == 0) {
    protocolReportInfo(out);
  } else if (strcmp(line, "M119") == 0) {
    reportEndstops(out);
  } else if (strcmp(line, "M400") == 0) {
    out.println((motionIsBusy() || s_hasDeferredMove || homingIsActive() || safetyIsDwellActive()) ? "BUSY" : "OK");
  } else if (strcmp(line, "M410") == 0 || strcmp(line, "$STOP") == 0 || strcmp(line, "STOP") == 0) {
    // Immediate soft-stop: flush lookahead queue & halt motion while keeping motors ENABLED (holding torque ON)
    s_hasDeferredMove = false;
    homingCancel();
    safetyCancelDwell();
    motionStopImmediate();
    if (safetyGetState() == STATE_MOVING || safetyGetState() == STATE_HOMING) {
      safetySetState(STATE_IDLE);
    }
    out.println("OK:STOPPED");
  } else if (strcmp(line, "M17") == 0) {
    RobotState st = safetyGetState();
    if (st == STATE_ESTOP || st == STATE_FAULT) {
      out.println("ERR:SEND_M999_FIRST");
      return;
    }
    motionSetMotorsEnabled(true);
    out.println("OK:MOTORS_ON");
  } else if (strcmp(line, "M18") == 0 || strcmp(line, "M84") == 0) {
    s_hasDeferredMove = false;
    homingCancel();
    motionStopImmediate();
    motionSetMotorsEnabled(false);
    if (safetyGetState() == STATE_MOVING) safetySetState(STATE_IDLE);
    out.println("OK:MOTORS_OFF");
  } else if (strcmp(line, "M3") == 0 || strncmp(line, "M3 ", 3) == 0) {
    float wMm = -1.0f;
    float sVal = -1.0f;
    if (parseKeyFloat(line, "W", wMm) && wMm >= 0.0f) {
      gripperSetMm(wMm);
    } else if (parseKeyFloat(line, "S", sVal) && sVal >= 0.0f && sVal <= g_config.gripperMaxMm) {
      gripperSetMm(sVal);
    } else {
      gripperSetMm(0.0f); // Default M3 / M3 S1000 closes gripper to 0 mm
    }
    out.print("OK:GRIP,");
    out.println(gripperGetCurrentMm(), 1);
  } else if (strcmp(line, "M5") == 0 || strncmp(line, "M5 ", 3) == 0) {
    gripperSetMm(g_config.gripperMaxMm);
    out.print("OK:GRIP,");
    out.println(gripperGetCurrentMm(), 1);
  } else if (strncmp(line, "M280 ", 5) == 0) {
    float sMm = 0.0f;
    if (parseKeyFloat(line, "S", sMm)) {
      gripperSetMm(sMm);
      out.print("OK:GRIP,");
      out.println(gripperGetCurrentMm(), 1);
    } else {
      out.println("ERR:BAD_ARGS");
    }
  } else if (strcmp(line, "M999") == 0) {
    if (safetyClearEstopOrFault()) {
      out.println("OK:ESTOP_CLEARED");
    } else {
      out.println("ERR:HW_ESTOP_PRESSED");
    }
  } else if (strcmp(line, "G90") == 0) {
    s_relativeMode = false;
    out.println("OK");
  } else if (strcmp(line, "G91") == 0) {
    s_relativeMode = true;
    out.println("OK");
  } else if (strcmp(line, "G21") == 0 || strcmp(line, "M2") == 0) {
    out.println("OK");
  } else {
    out.print("ERR:UNKNOWN_CMD:");
    out.println(line);
  }
}

void protocolPollSerial(Stream &io) {
  while (io.available()) {
    char c = (char)io.read();
    // Realtime soft-reset / E-STOP byte (Ctrl-X, sent by API before M112)
    if (c == '\x18') {
      s_rxLen = 0;
      s_rxOverflow = false;
      s_hasDeferredMove = false;
      homingCancel();
      gripperRelease();
      safetyTriggerEstop(ERR_ESTOP_SW);
      safetyConsumePendingEvents(io);
      continue;
    }
    if (c == '\n' || c == '\r') {
      if (s_rxOverflow) {
        s_rxOverflow = false;
        s_rxLen = 0;
        io.println("ERR:RX_OVERFLOW");
      } else if (s_rxLen > 0) {
        s_rxBuf[s_rxLen] = '\0';
        s_rxLen = 0;
        protocolHandleLine(s_rxBuf, io);
      }
    } else if (!s_rxOverflow) {
      if (s_rxLen < RX_BUFFER_SIZE - 1) {
        s_rxBuf[s_rxLen++] = c;
      } else {
        s_rxOverflow = true;
      }
    }
  }
}
