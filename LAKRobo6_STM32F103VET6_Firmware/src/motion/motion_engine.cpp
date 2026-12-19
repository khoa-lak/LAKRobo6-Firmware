#include <Arduino.h>
#include <math.h>
#include "motion_engine.h"
#include "board_config.h"
#include "hal/hal_mcu.h"
#include "config_store/config_store.h"
#include "safety/safety_manager.h"

enum MotionMode : uint8_t {
  MOTION_IDLE = 0,
  MOTION_COORDINATED,
  MOTION_SINGLE_AXIS
};

static const uint8_t STEP_PINS[NUM_AXES] = { STEP1, STEP2, STEP3, STEP4, STEP5, STEP6 };
static const uint8_t DIR_PINS[NUM_AXES]  = { DIR1,  DIR2,  DIR3,  DIR4,  DIR5,  DIR6  };
static const uint8_t LIMIT_PINS[NUM_AXES] = { LIMIT1, LIMIT2, LIMIT3, LIMIT4, LIMIT5, LIMIT6 };
static const uint8_t EN_GROUP_PINS[NUM_EN_GROUPS] = EN_GROUP_PIN_LIST;

static FastPin s_stepFast[NUM_AXES];
static FastPin s_dirFast[NUM_AXES];
static FastPin s_limitFast[NUM_AXES];
static FastPin s_enFast[NUM_EN_GROUPS];
#if BOARD_HAS_HW_ESTOP && defined(HW_ESTOP_PIN)
static FastPin s_hwEstopFast;
#endif

static HardwareTimer *s_stepTimer = nullptr;

// Shared ISR state
static volatile bool s_motorsEnabled = false;
static volatile MotionMode s_mode = MOTION_IDLE;
static volatile long s_currentSteps[NUM_AXES] = {0};
static volatile int8_t s_axisDirSign[NUM_AXES] = {1, 1, 1, 1, 1, 1};

// Coordinated Bresenham + trapezoidal profile state
static volatile uint32_t s_coordDominant = 0;
static volatile uint32_t s_coordRemaining = 0;
static volatile uint32_t s_coordTarget[NUM_AXES] = {0};
static volatile uint32_t s_coordAccum[NUM_AXES] = {0};

static volatile uint32_t s_masterPhaseAccum = 0;
static volatile uint32_t s_masterPhaseInc = 0;
static volatile uint32_t s_peakPhaseInc = 0;
static volatile uint32_t s_minPhaseInc = 1;
static volatile uint32_t s_rampIncPerMs = 1;
static volatile uint32_t s_accelEndRemaining = 0;
static volatile uint32_t s_decelStartRemaining = 0;

// Single-axis homing jog state
static volatile uint8_t s_singleAxis = 0;
static volatile int32_t s_singleRemaining = 0; // -1 = continuous until limit
static volatile uint8_t s_singleStopMode = LIMIT_STOP_NONE;
static volatile uint32_t s_singlePhaseAccum = 0;
static volatile uint32_t s_singlePhaseInc = 0;

// 1 kHz control tick divider inside step timer ISR
static const uint16_t TICK_1KHZ_DIV = (uint16_t)(STEP_TIMER_HZ / CONTROL_TICK_HZ);
static volatile uint16_t s_tickDivCount = 0;

static inline bool readRawLimitFast(int axis) {
  bool pinHigh = s_limitFast[axis].readHigh();
  bool triggered = (g_config.limitActiveState == HIGH) ? pinHigh : !pinHigh;
  return g_config.limitInvert[axis] ? !triggered : triggered;
}

bool motionReadRawLimitTriggered(int axis) {
  if (axis < 0 || axis >= NUM_AXES) return false;
  return readRawLimitFast(axis);
}

static uint32_t speedToPhaseInc(float stepsPerSec) {
  float hardMax = (float)(STEP_TIMER_HZ - 1000UL);
  float clamped = constrain(stepsPerSec, 0.0f, hardMax);
  double inc = ((double)clamped * 4294967296.0) / (double)STEP_TIMER_HZ;
  if (inc >= 4294967295.0) return 4294967295UL;
  return (uint32_t)inc;
}

static inline void pulseMaskWaitAndClear(uint8_t stepMask) {
  if (!stepMask) return;
  delayMicroseconds(STEP_PULSE_US);
  for (int i = 0; i < NUM_AXES; i++) {
    if (stepMask & (1U << i)) {
      s_stepFast[i].setLow();
    }
  }
}

static void onControlTick1kHz() {
  // 1. Sample raw limits & optional HW E-stop
  bool rawLimits[NUM_AXES];
  for (int i = 0; i < NUM_AXES; i++) {
    rawLimits[i] = readRawLimitFast(i);
  }
  bool rawEstop = false;
#if BOARD_HAS_HW_ESTOP && defined(HW_ESTOP_PIN)
  bool pinHigh = s_hwEstopFast.readHigh();
  #if defined(HW_ESTOP_ACTIVE_LOW) && HW_ESTOP_ACTIVE_LOW
    rawEstop = !pinHigh;
  #else
    rawEstop = pinHigh;
  #endif
#endif
  safetyTick1kHz(rawLimits, rawEstop);

  // 2. Update trapezoidal velocity ramp for coordinated motion (pure integer math)
  if (s_mode == MOTION_COORDINATED && s_motorsEnabled) {
    uint32_t rem = s_coordRemaining;
    uint32_t cur = s_masterPhaseInc;
    if (rem > s_accelEndRemaining) {
      // Acceleration phase
      if (cur < s_peakPhaseInc) {
        uint32_t gap = s_peakPhaseInc - cur;
        cur = (gap > s_rampIncPerMs) ? (cur + s_rampIncPerMs) : s_peakPhaseInc;
      }
    } else if (rem <= s_decelStartRemaining) {
      // Deceleration phase
      if (cur > s_minPhaseInc + s_rampIncPerMs) {
        cur -= s_rampIncPerMs;
      } else {
        cur = s_minPhaseInc;
      }
    } else {
      // Cruise phase
      cur = s_peakPhaseInc;
    }
    s_masterPhaseInc = cur;
  }
}

static void onStepTimerISR() {
  // 1 kHz housekeeping tick (debounce, HW E-stop, comms WDG, velocity ramp)
  if (++s_tickDivCount >= TICK_1KHZ_DIV) {
    s_tickDivCount = 0;
    onControlTick1kHz();
  }

  MotionMode mode = s_mode;
  if (mode == MOTION_IDLE || !s_motorsEnabled) {
    return;
  }

  RobotState st = safetyGetState();
  if (st == STATE_ESTOP || st == STATE_FAULT) {
    s_mode = MOTION_IDLE;
    return;
  }

  if (mode == MOTION_COORDINATED) {
    if (s_coordRemaining == 0) {
      s_mode = MOTION_IDLE;
      return;
    }

    uint32_t prev = s_masterPhaseAccum;
    uint32_t next = prev + s_masterPhaseInc;
    s_masterPhaseAccum = next;

    if (next < prev) {
      // Hard limit guard during normal moves (only stops if moving INTO the home/limit side)
      if (g_config.hardLimitsEnabled) {
        for (int i = 0; i < NUM_AXES; i++) {
          if (s_coordTarget[i] > 0 && safetyIsLimitTriggered(i) &&
              s_axisDirSign[i] == g_config.homeDir[i]) {
            s_mode = MOTION_IDLE;
            safetyTriggerFault(ERR_HARD_LIMIT, (int8_t)i);
            return;
          }
        }
      }

      uint8_t stepMask = 0;
      const uint32_t dom = s_coordDominant;
      for (int i = 0; i < NUM_AXES; i++) {
        uint32_t tgt = s_coordTarget[i];
        if (tgt == 0) continue;
        uint32_t acc = s_coordAccum[i] + tgt;
        if (acc >= dom) {
          acc -= dom;
          s_stepFast[i].setHigh();
          stepMask |= (1U << i);
          s_currentSteps[i] += s_axisDirSign[i];
        }
        s_coordAccum[i] = acc;
      }

      s_coordRemaining--;
      if (s_coordRemaining == 0) {
        s_mode = MOTION_IDLE;
      }

      pulseMaskWaitAndClear(stepMask);
    }
  } else if (mode == MOTION_SINGLE_AXIS) {
    const uint8_t ax = s_singleAxis;
    const uint8_t stopMode = s_singleStopMode;

    if (stopMode == LIMIT_STOP_ON_TRIGGER && safetyIsLimitTriggered(ax)) {
      s_mode = MOTION_IDLE;
      return;
    }
    if (stopMode == LIMIT_STOP_ON_CLEAR && !safetyIsLimitTriggered(ax)) {
      s_mode = MOTION_IDLE;
      return;
    }
    if (s_singleRemaining == 0) {
      s_mode = MOTION_IDLE;
      return;
    }

    uint32_t prev = s_singlePhaseAccum;
    uint32_t next = prev + s_singlePhaseInc;
    s_singlePhaseAccum = next;

    if (next < prev) {
      s_stepFast[ax].setHigh();
      s_currentSteps[ax] += s_axisDirSign[ax];
      if (s_singleRemaining > 0) {
        s_singleRemaining--;
        if (s_singleRemaining == 0) {
          s_mode = MOTION_IDLE;
        }
      }
      delayMicroseconds(STEP_PULSE_US);
      s_stepFast[ax].setLow();
    }
  }
}

void motionInit() {
  for (int i = 0; i < NUM_EN_GROUPS; i++) {
    pinMode(EN_GROUP_PINS[i], OUTPUT);
    s_enFast[i].bind(EN_GROUP_PINS[i]);
  }

  for (int i = 0; i < NUM_AXES; i++) {
    pinMode(LIMIT_PINS[i], LIMIT_INPUT_MODE);
    s_limitFast[i].bind(LIMIT_PINS[i]);

    pinMode(STEP_PINS[i], OUTPUT);
    s_stepFast[i].bind(STEP_PINS[i]);
    s_stepFast[i].setLow();

    pinMode(DIR_PINS[i], OUTPUT);
    s_dirFast[i].bind(DIR_PINS[i]);
    s_dirFast[i].write(g_config.dirInvert[i] != 0);
  }

#if BOARD_HAS_HW_ESTOP && defined(HW_ESTOP_PIN)
  pinMode(HW_ESTOP_PIN, INPUT_PULLUP);
  s_hwEstopFast.bind(HW_ESTOP_PIN);
#endif

  motionSetMotorsEnabled(false);

  s_stepTimer = new HardwareTimer(STEP_TIMER_INSTANCE);
  s_stepTimer->setOverflow(STEP_TIMER_HZ, HERTZ_FORMAT);
  s_stepTimer->attachInterrupt(onStepTimerISR);
  s_stepTimer->resume();
}

void motionApplyPolarityConfig() {
  motionSetMotorsEnabled(s_motorsEnabled);
  for (int i = 0; i < NUM_AXES; i++) {
    bool pinHigh = (s_axisDirSign[i] > 0) ^ (g_config.dirInvert[i] != 0);
    s_dirFast[i].write(pinHigh);
  }
}

void motionSetMotorsEnabled(bool enabled) {
  s_motorsEnabled = enabled;
  bool activeHigh = (g_config.enActiveLevel == HIGH);
  bool pinHigh = enabled ? activeHigh : !activeHigh;
  for (int i = 0; i < NUM_EN_GROUPS; i++) {
    s_enFast[i].write(pinHigh);
  }
}

bool motionAreMotorsEnabled() {
  return s_motorsEnabled;
}

void motionStopImmediate() {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  s_mode = MOTION_IDLE;
  s_coordRemaining = 0;
  s_singleRemaining = 0;
  s_singleStopMode = LIMIT_STOP_NONE;
  if (!primask) __enable_irq();
}

bool motionIsBusy() {
  return s_mode != MOTION_IDLE;
}

bool motionIsAxisBusy(int axis) {
  if (axis < 0 || axis >= NUM_AXES) return false;
  noInterrupts();
  MotionMode m = s_mode;
  bool busy = (m == MOTION_SINGLE_AXIS && s_singleAxis == axis) ||
              (m == MOTION_COORDINATED && s_coordTarget[axis] > 0);
  interrupts();
  return busy;
}

long motionGetCurrentSteps(int axis) {
  if (axis < 0 || axis >= NUM_AXES) return 0;
  noInterrupts();
  long st = s_currentSteps[axis];
  interrupts();
  return st;
}

void motionSetCurrentSteps(int axis, long steps) {
  if (axis < 0 || axis >= NUM_AXES) return;
  noInterrupts();
  s_currentSteps[axis] = steps;
  interrupts();
}

float motionStepsToDeg(int axis, long steps) {
  if (axis < 0 || axis >= NUM_AXES || g_config.stepsPerDeg[axis] <= 0.0f) return 0.0f;
  return (float)steps / g_config.stepsPerDeg[axis];
}

float motionGetCurrentDeg(int axis) {
  return motionStepsToDeg(axis, motionGetCurrentSteps(axis));
}

long motionDegToStepsClamped(int axis, float deg) {
  float clamped = constrain(deg, g_config.jointMinDeg[axis], g_config.jointMaxDeg[axis]);
  return lroundf(clamped * g_config.stepsPerDeg[axis]);
}

bool motionStartCoordinatedDeg(const float targetDeg[NUM_AXES], float speedFeedPct, bool &anyMovedOut) {
  anyMovedOut = false;

  if (!s_motorsEnabled) {
    motionSetMotorsEnabled(true);
  }

  float fScale = constrain(speedFeedPct, SPEED_FEED_MIN_PCT, SPEED_FEED_MAX_PCT) / 100.0f;
  float hardCap = min(g_config.maxStepsLimit, (float)(STEP_TIMER_HZ - 1000UL));

  long deltaSteps[NUM_AXES];
  uint32_t absSteps[NUM_AXES];
  uint32_t dominant = 0;

  noInterrupts();
  for (int i = 0; i < NUM_AXES; i++) {
    long target = motionDegToStepsClamped(i, targetDeg[i]);
    deltaSteps[i] = target - s_currentSteps[i];
    uint32_t ad = (uint32_t)labs(deltaSteps[i]);
    absSteps[i] = ad;
    if (ad > dominant) dominant = ad;
  }
  interrupts();

  if (dominant == 0) {
    return true;
  }

  // Constrain virtual master speed & accel so NO axis exceeds its own limits
  float vMaster = hardCap;
  float aMaster = max(50.0f, g_config.motorAccel);

  for (int i = 0; i < NUM_AXES; i++) {
    if (absSteps[i] == 0) continue;
    float ratio = (float)absSteps[i] / (float)dominant;
    float effSpeed = constrain(g_config.axisMaxSpeed[i] * fScale, DEFAULT_MIN_STEP_SPEED_S, hardCap);
    float effAccel = max(50.0f, min(g_config.axisAccel[i], g_config.motorAccel));

    float vLimit = effSpeed / ratio;
    float aLimit = effAccel / ratio;
    if (vLimit < vMaster) vMaster = vLimit;
    if (aLimit < aMaster) aMaster = aLimit;
  }

  vMaster = constrain(vMaster, DEFAULT_MIN_STEP_SPEED_S, hardCap);
  float vStart = min(vMaster, DEFAULT_MIN_STEP_SPEED_S);

  // Precompute exact trapezoidal (or triangular) switchover points in remaining master steps
  float accelDistF = (vMaster * vMaster - vStart * vStart) / (2.0f * aMaster);
  if (accelDistF < 0.0f) accelDistF = 0.0f;

  uint32_t accelEndRem = 0;
  uint32_t decelStartRem = 0;
  if (2.0f * accelDistF >= (float)dominant) {
    // Triangular profile (move too short to reach peak speed)
    decelStartRem = dominant / 2UL;
    accelEndRem = dominant - decelStartRem;
  } else {
    uint32_t dAcc = (uint32_t)ceilf(accelDistF);
    accelEndRem = dominant - dAcc;
    decelStartRem = dAcc;
  }

  uint32_t peakInc = speedToPhaseInc(vMaster);
  uint32_t minInc = max(1UL, speedToPhaseInc(vStart));
  uint32_t rampPerMs = max(1UL, speedToPhaseInc(aMaster / (float)CONTROL_TICK_HZ));

  // Set DIR pins before enabling timer stepping (5 us setup for optocoupled drivers like TB6600/DM542)
  for (int i = 0; i < NUM_AXES; i++) {
    int8_t dirSign = (deltaSteps[i] >= 0) ? 1 : -1;
    s_axisDirSign[i] = dirSign;
    bool pinHigh = (dirSign > 0) ^ (g_config.dirInvert[i] != 0);
    s_dirFast[i].write(pinHigh);
  }
  delayMicroseconds(5);

  noInterrupts();
  s_coordDominant = dominant;
  s_coordRemaining = dominant;
  for (int i = 0; i < NUM_AXES; i++) {
    s_coordTarget[i] = absSteps[i];
    s_coordAccum[i] = dominant / 2UL;
  }
  s_peakPhaseInc = peakInc;
  s_minPhaseInc = minInc;
  s_masterPhaseInc = minInc;
  s_rampIncPerMs = rampPerMs;
  s_accelEndRemaining = accelEndRem;
  s_decelStartRemaining = decelStartRem;
  s_masterPhaseAccum = 0;
  s_mode = MOTION_COORDINATED;
  interrupts();

  safetyCancelDwell();
  safetySetState(STATE_MOVING);
  anyMovedOut = true;
  return true;
}

void motionStartSingleAxis(int axis, int8_t dirSign, float speedStepsPerSec,
                           int32_t stepsCount, MotionStopMode stopMode) {
  if (axis < 0 || axis >= NUM_AXES) return;
  int8_t sign = (dirSign >= 0) ? 1 : -1;
  bool pinHigh = (sign > 0) ^ (g_config.dirInvert[axis] != 0);
  s_dirFast[axis].write(pinHigh);
  delayMicroseconds(5);

  uint32_t inc = speedToPhaseInc(speedStepsPerSec);

  noInterrupts();
  s_axisDirSign[axis] = sign;
  s_singleAxis = (uint8_t)axis;
  s_singlePhaseInc = inc;
  s_singlePhaseAccum = 0;
  s_singleRemaining = stepsCount;
  s_singleStopMode = stopMode;
  s_mode = (inc > 0 && stepsCount != 0) ? MOTION_SINGLE_AXIS : MOTION_IDLE;
  interrupts();
}

void motionUpdateState() {
  if (safetyGetState() == STATE_MOVING && s_mode == MOTION_IDLE) {
    safetySetState(STATE_IDLE);
  }
}
