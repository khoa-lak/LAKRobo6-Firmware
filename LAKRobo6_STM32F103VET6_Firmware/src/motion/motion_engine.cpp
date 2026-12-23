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
static long s_plannedSteps[NUM_AXES] = {0};
static volatile int8_t s_axisDirSign[NUM_AXES] = {1, 1, 1, 1, 1, 1};

// 16-Block Lookahead Velocity-Blending Ring Buffer
static const uint8_t QUEUE_MASK = (uint8_t)(MOTION_QUEUE_SIZE - 1U);

struct MotionBlock {
  uint32_t absSteps[NUM_AXES];
  uint32_t dominant;
  int8_t dirSign[NUM_AXES];
  float unitVec[NUM_AXES];
  float nominalSpeed;
  float accel;
  float maxEntrySpeed;
  uint32_t peakInc;
  uint32_t minInc;
  uint32_t entryInc;
  uint32_t exitInc;
  uint32_t rampPerMs;
  uint32_t accelEndRem;
  uint32_t decelStartRem;
};

static MotionBlock s_queue[MOTION_QUEUE_SIZE];
static volatile uint8_t s_qHead = 0;   // Currently executing block when s_qCount > 0
static volatile uint8_t s_qTail = 0;   // Next write slot
static volatile uint8_t s_qCount = 0;  // Number of blocks in queue (including active head)

// Active Coordinated Bresenham + trapezoidal profile registers (ISR-owned)
static volatile uint32_t s_coordDominant = 0;
static volatile uint32_t s_coordRemaining = 0;
static volatile uint32_t s_coordTarget[NUM_AXES] = {0};
static volatile uint32_t s_coordAccum[NUM_AXES] = {0};

static volatile uint32_t s_masterPhaseAccum = 0;
static volatile uint32_t s_masterPhaseInc = 0;
static volatile uint32_t s_peakPhaseInc = 0;
static volatile uint32_t s_minPhaseInc = 1;
static volatile uint32_t s_exitPhaseInc = 1;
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

static float phaseIncToSpeed(uint32_t phaseInc) {
  return (float)(((double)phaseInc * (double)STEP_TIMER_HZ) / 4294967296.0);
}

// Loads s_queue[s_qHead] into active ISR stepping registers. Must be called with IRQs disabled.
static inline void loadHeadBlockIntoISR_Locked(bool carryCurrentSpeed) {
  const MotionBlock &blk = s_queue[s_qHead];
  for (int i = 0; i < NUM_AXES; i++) {
    int8_t ds = blk.dirSign[i];
    s_axisDirSign[i] = ds;
    bool pinHigh = (ds > 0) ^ (g_config.dirInvert[i] != 0);
    s_dirFast[i].write(pinHigh);
    s_coordTarget[i] = blk.absSteps[i];
    s_coordAccum[i] = blk.dominant / 2UL;
  }
  s_coordDominant = blk.dominant;
  s_coordRemaining = blk.dominant;
  s_peakPhaseInc = blk.peakInc;
  s_minPhaseInc = blk.minInc;
  s_exitPhaseInc = blk.exitInc;
  s_rampIncPerMs = blk.rampPerMs;
  s_accelEndRemaining = blk.accelEndRem;
  s_decelStartRemaining = blk.decelStartRem;

  uint32_t startInc = blk.entryInc;
  if (carryCurrentSpeed && s_masterPhaseInc > blk.minInc) {
    // Seamless velocity handoff across lookahead blocks
    startInc = s_masterPhaseInc;
    if (startInc > blk.peakInc) startInc = blk.peakInc;
    if (startInc < blk.minInc) startInc = blk.minInc;
  }
  s_masterPhaseInc = startInc;
  if (!carryCurrentSpeed) {
    s_masterPhaseAccum = 0;
  }
  s_mode = MOTION_COORDINATED;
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

  // 2. Update trapezoidal velocity ramp for coordinated motion (pure integer math, blends to s_exitPhaseInc)
  if (s_mode == MOTION_COORDINATED && s_motorsEnabled) {
    uint32_t rem = s_coordRemaining;
    uint32_t cur = s_masterPhaseInc;
    uint32_t targetExit = (s_exitPhaseInc > s_minPhaseInc) ? s_exitPhaseInc : s_minPhaseInc;
    if (rem <= s_decelStartRemaining) {
      // Deceleration phase toward blended junction exit speed (or vMin on final block)
      if (cur > targetExit + s_rampIncPerMs) {
        cur -= s_rampIncPerMs;
      } else {
        cur = targetExit;
      }
    } else if (rem > s_accelEndRemaining) {
      // Acceleration phase toward nominal cruise speed
      if (cur < s_peakPhaseInc) {
        uint32_t gap = s_peakPhaseInc - cur;
        cur = (gap > s_rampIncPerMs) ? (cur + s_rampIncPerMs) : s_peakPhaseInc;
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
    s_qHead = 0;
    s_qTail = 0;
    s_qCount = 0;
    return;
  }

  if (mode == MOTION_COORDINATED) {
    if (s_coordRemaining == 0) {
      if (s_qCount > 0) {
        s_qHead = (uint8_t)((s_qHead + 1U) & QUEUE_MASK);
        s_qCount--;
      }
      if (s_qCount > 0) {
        loadHeadBlockIntoISR_Locked(true);
      } else {
        s_mode = MOTION_IDLE;
      }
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
            s_qHead = 0;
            s_qTail = 0;
            s_qCount = 0;
            for (int k = 0; k < NUM_AXES; k++) s_plannedSteps[k] = s_currentSteps[k];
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

      pulseMaskWaitAndClear(stepMask);

      s_coordRemaining--;
      if (s_coordRemaining == 0) {
        // Immediately advance to the next lookahead block at end of tick (37 us DIR setup before next tick!)
        if (s_qCount > 0) {
          s_qHead = (uint8_t)((s_qHead + 1U) & QUEUE_MASK);
          s_qCount--;
        }
        if (s_qCount > 0) {
          loadHeadBlockIntoISR_Locked(true);
        } else {
          s_mode = MOTION_IDLE;
        }
      }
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
  s_qHead = 0;
  s_qTail = 0;
  s_qCount = 0;
  for (int i = 0; i < NUM_AXES; i++) {
    s_plannedSteps[i] = s_currentSteps[i];
  }
  if (!primask) __enable_irq();
}

bool motionIsBusy() {
  return (s_mode != MOTION_IDLE) || (s_qCount > 0);
}

bool motionIsQueueFull() {
  return s_qCount >= (MOTION_QUEUE_SIZE - 1U);
}

uint8_t motionGetQueueCount() {
  return s_qCount;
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
  s_plannedSteps[axis] = steps;
  interrupts();
}

float motionStepsToDeg(int axis, long steps) {
  if (axis < 0 || axis >= NUM_AXES || g_config.stepsPerDeg[axis] <= 0.0f) return 0.0f;
  return (float)steps / g_config.stepsPerDeg[axis];
}

float motionGetCurrentDeg(int axis) {
  return motionStepsToDeg(axis, motionGetCurrentSteps(axis));
}

float motionGetPlannedDeg(int axis) {
  if (axis < 0 || axis >= NUM_AXES) return 0.0f;
  noInterrupts();
  long st = (s_qCount > 0) ? s_plannedSteps[axis] : s_currentSteps[axis];
  s_plannedSteps[axis] = st;
  interrupts();
  return motionStepsToDeg(axis, st);
}

long motionDegToStepsClamped(int axis, float deg) {
  float clamped = constrain(deg, g_config.jointMinDeg[axis], g_config.jointMaxDeg[axis]);
  return lroundf(clamped * g_config.stepsPerDeg[axis]);
}

static void computeBlockTrapezoid(uint32_t dominant, float vNom, float accel,
                                  float vEntry, float vExit,
                                  uint32_t &outAccelEndRem, uint32_t &outDecelStartRem) {
  float dAcc = (vNom > vEntry) ? ((vNom * vNom - vEntry * vEntry) / (2.0f * accel)) : 0.0f;
  float dDec = (vNom > vExit)  ? ((vNom * vNom - vExit * vExit)  / (2.0f * accel)) : 0.0f;
  if (dAcc < 0.0f) dAcc = 0.0f;
  if (dDec < 0.0f) dDec = 0.0f;

  float domF = (float)dominant;
  if (dAcc + dDec <= domF) {
    uint32_t accSteps = (uint32_t)ceilf(dAcc);
    uint32_t decSteps = (uint32_t)ceilf(dDec);
    if (accSteps > dominant) accSteps = dominant;
    if (decSteps > dominant) decSteps = dominant;
    outAccelEndRem = dominant - accSteps;
    outDecelStartRem = decSteps;
  } else {
    // Short / triangular block that peaks below vNom between vEntry and vExit
    float decF = (2.0f * accel * domF + vEntry * vEntry - vExit * vExit) / (4.0f * accel);
    decF = constrain(decF, 0.0f, domF);
    uint32_t decSteps = (uint32_t)ceilf(decF);
    if (decSteps > dominant) decSteps = dominant;
    outDecelStartRem = decSteps;
    outAccelEndRem = decSteps;
  }
}

// Reverse + Forward lookahead velocity planner across all queued blocks (GRBL-style, <35 us, IRQs remain ON)
static void plannerRecalculate() {
  uint8_t head;
  uint8_t count;
  uint32_t liveInc;
  uint32_t liveRem;

  noInterrupts();
  head = s_qHead;
  count = s_qCount;
  liveInc = s_masterPhaseInc;
  liveRem = s_coordRemaining;
  interrupts();

  if (count == 0) return;

  struct PlanSnap {
    uint32_t dominant;
    float vNom;
    float accel;
    float maxEntry;
  };
  PlanSnap snap[MOTION_QUEUE_SIZE];
  float vEntry[MOTION_QUEUE_SIZE];
  float vExit[MOTION_QUEUE_SIZE];
  uint32_t newEntryInc[MOTION_QUEUE_SIZE];
  uint32_t newExitInc[MOTION_QUEUE_SIZE];
  uint32_t newAccEnd[MOTION_QUEUE_SIZE];
  uint32_t newDecStart[MOTION_QUEUE_SIZE];

  for (uint8_t k = 0; k < count; k++) {
    const MotionBlock &b = s_queue[(head + k) & QUEUE_MASK];
    snap[k].dominant = b.dominant;
    snap[k].vNom = b.nominalSpeed;
    snap[k].accel = b.accel;
    snap[k].maxEntry = b.maxEntrySpeed;
  }

  // Block 0 is already executing in ISR at speed liveInc with liveRem remaining steps
  float vCur = max(DEFAULT_MIN_STEP_SPEED_S, phaseIncToSpeed(liveInc));
  vEntry[0] = vCur;

  // 1. Reverse pass: guarantee we can always decelerate down to DEFAULT_MIN_STEP_SPEED_S at end of queue
  for (int k = (int)count - 1; k >= 1; k--) {
    vExit[k] = (k == (int)count - 1) ? DEFAULT_MIN_STEP_SPEED_S : vEntry[k + 1];
    float maxIn = sqrtf(vExit[k] * vExit[k] + 2.0f * snap[k].accel * (float)snap[k].dominant);
    vEntry[k] = min(snap[k].maxEntry, maxIn);
  }
  vExit[0] = (count == 1) ? DEFAULT_MIN_STEP_SPEED_S : vEntry[1];

  // 2. Forward pass: cap exit velocities by reachable acceleration from actual entry speed
  uint32_t dom0ForFwd = (liveRem > 0 && liveRem <= snap[0].dominant) ? liveRem : snap[0].dominant;
  float maxOut0 = sqrtf(vEntry[0] * vEntry[0] + 2.0f * snap[0].accel * (float)dom0ForFwd);
  if (vExit[0] > maxOut0) vExit[0] = maxOut0;

  for (uint8_t k = 1; k < count; k++) {
    vEntry[k] = vExit[k - 1];
    float maxOut = sqrtf(vEntry[k] * vEntry[k] + 2.0f * snap[k].accel * (float)snap[k].dominant);
    if (vExit[k] > maxOut) vExit[k] = maxOut;
  }

  // 3. Precompute integer phase increments & switchover step counts outside IRQ lock
  for (uint8_t k = 0; k < count; k++) {
    newEntryInc[k] = max(1UL, speedToPhaseInc(vEntry[k]));
    newExitInc[k]  = max(1UL, speedToPhaseInc(vExit[k]));
    uint32_t effDom = (k == 0 && liveRem > 0 && liveRem <= snap[0].dominant) ? liveRem : snap[0].dominant;
    if (k > 0) effDom = snap[k].dominant;
    computeBlockTrapezoid(effDom, snap[k].vNom, snap[k].accel, vEntry[k], vExit[k],
                          newAccEnd[k], newDecStart[k]);
  }

  // 4. Commit updated integer thresholds atomically (< 3 us IRQ lock)
  noInterrupts();
  uint8_t curCount = s_qCount;
  uint8_t popped = (uint8_t)((s_qHead - head) & QUEUE_MASK);
  if (curCount > 0 && popped < count) {
    for (uint8_t k = popped; k < count; k++) {
      MotionBlock &b = s_queue[(head + k) & QUEUE_MASK];
      b.entryInc = newEntryInc[k];
      b.exitInc = newExitInc[k];
      b.accelEndRem = newAccEnd[k];
      b.decelStartRem = newDecStart[k];
    }
    // Live update active head block so it skips decelerating when a continuation block was appended!
    s_exitPhaseInc = newExitInc[popped];
    s_accelEndRemaining = newAccEnd[popped];
    s_decelStartRemaining = newDecStart[popped];
  }
  interrupts();
}

bool motionStartCoordinatedDeg(const float targetDeg[NUM_AXES], float speedFeedPct, bool &anyMovedOut) {
  anyMovedOut = false;
  if (motionIsQueueFull()) {
    return false;
  }

  if (!s_motorsEnabled) {
    motionSetMotorsEnabled(true);
  }

  float fScale = constrain(speedFeedPct, SPEED_FEED_MIN_PCT, SPEED_FEED_MAX_PCT) / 100.0f;
  float hardCap = min(g_config.maxStepsLimit, (float)(STEP_TIMER_HZ - 1000UL));

  long baseSteps[NUM_AXES];
  noInterrupts();
  if (s_qCount == 0 && s_mode == MOTION_IDLE) {
    for (int i = 0; i < NUM_AXES; i++) s_plannedSteps[i] = s_currentSteps[i];
  }
  for (int i = 0; i < NUM_AXES; i++) baseSteps[i] = s_plannedSteps[i];
  interrupts();

  long targetSteps[NUM_AXES];
  long deltaSteps[NUM_AXES];
  uint32_t absSteps[NUM_AXES];
  uint32_t dominant = 0;
  float normSq = 0.0f;

  for (int i = 0; i < NUM_AXES; i++) {
    targetSteps[i] = motionDegToStepsClamped(i, targetDeg[i]);
    deltaSteps[i] = targetSteps[i] - baseSteps[i];
    uint32_t ad = (uint32_t)labs(deltaSteps[i]);
    absSteps[i] = ad;
    if (ad > dominant) dominant = ad;
    float df = (float)deltaSteps[i];
    normSq += df * df;
  }

  if (dominant == 0) {
    return true;
  }

  float invNorm = (normSq > 0.0f) ? (1.0f / sqrtf(normSq)) : 0.0f;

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
  float vMin = min(vMaster, DEFAULT_MIN_STEP_SPEED_S);

  // Fill new block in s_queue[s_qTail] before publishing
  uint8_t writeIdx = s_qTail;
  MotionBlock &blk = s_queue[writeIdx];
  blk.dominant = dominant;
  blk.nominalSpeed = vMaster;
  blk.accel = aMaster;
  for (int i = 0; i < NUM_AXES; i++) {
    blk.absSteps[i] = absSteps[i];
    blk.dirSign[i] = (deltaSteps[i] >= 0) ? 1 : -1;
    blk.unitVec[i] = (float)deltaSteps[i] * invNorm;
  }

  // Compute safe junction entry velocity with previous queued block via 6D cosine angle
  float maxJunctionSpeed = vMin;
  uint8_t prevCount = s_qCount;
  if (prevCount > 0) {
    uint8_t prevIdx = (uint8_t)((writeIdx - 1U) & QUEUE_MASK);
    const MotionBlock &prev = s_queue[prevIdx];
    float cosTheta = 0.0f;
    for (int i = 0; i < NUM_AXES; i++) {
      cosTheta += prev.unitVec[i] * blk.unitVec[i];
    }
    float vPairMin = min(prev.nominalSpeed, vMaster);
    if (cosTheta >= 0.9990f) {
      // Collinear segments -> 100% seamless cruise speed
      maxJunctionSpeed = vPairMin;
    } else if (cosTheta > -0.08f) {
      // Smooth curve (MoveC / MoveL / blended MoveJ): cap instantaneous vector velocity step <= vJerk
      float sinHalf = sqrtf(max(0.0f, 0.5f * (1.0f - cosTheta)));
      float vJerk = max(140.0f, 0.48f * vPairMin);
      float vCorner = (sinHalf > 0.001f) ? (vJerk / (2.0f * sinHalf)) : vPairMin;
      maxJunctionSpeed = constrain(vCorner, vMin, vPairMin);
    } else {
      // Sharp reversal (> ~95 deg) -> decelerate safely to vMin before reversing
      maxJunctionSpeed = vMin;
    }
  }
  blk.maxEntrySpeed = maxJunctionSpeed;

  blk.peakInc = speedToPhaseInc(vMaster);
  blk.minInc  = max(1UL, speedToPhaseInc(vMin));
  blk.entryInc = blk.minInc;
  blk.exitInc  = blk.minInc;
  blk.rampPerMs = max(1UL, speedToPhaseInc(aMaster / (float)CONTROL_TICK_HZ));
  computeBlockTrapezoid(dominant, vMaster, aMaster, vMin, vMin, blk.accelEndRem, blk.decelStartRem);

  bool startedFromIdle = false;
  noInterrupts();
  for (int i = 0; i < NUM_AXES; i++) {
    s_plannedSteps[i] = targetSteps[i];
  }
  s_qTail = (uint8_t)((writeIdx + 1U) & QUEUE_MASK);
  s_qCount++;
  if (s_mode == MOTION_IDLE) {
    // Set DIR pins with 5 us optocoupler setup when starting fresh from IDLE
    for (int i = 0; i < NUM_AXES; i++) {
      bool pinHigh = (blk.dirSign[i] > 0) ^ (g_config.dirInvert[i] != 0);
      s_dirFast[i].write(pinHigh);
    }
    startedFromIdle = true;
  }
  interrupts();

  if (startedFromIdle) {
    delayMicroseconds(5);
    noInterrupts();
    if (s_qCount > 0 && s_mode == MOTION_IDLE) {
      loadHeadBlockIntoISR_Locked(false);
    }
    interrupts();
  } else {
    plannerRecalculate();
  }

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
  if (safetyGetState() == STATE_MOVING && !motionIsBusy()) {
    safetySetState(STATE_IDLE);
  }
}
