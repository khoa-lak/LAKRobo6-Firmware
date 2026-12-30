#include <Arduino.h>
#include "safety_manager.h"
#include "board_config.h"
#include "config_store/config_store.h"
#include "motion/motion_engine.h"

static volatile RobotState s_state = STATE_IDLE;
static volatile ErrorCode s_error = ERR_NONE;
static volatile int8_t s_errorAxis = -1;
static volatile uint8_t s_homedMask = 0;

// Debounce counters (0..DEBOUNCE_MS)
static volatile uint8_t s_limitCount[NUM_AXES] = {0};
static volatile bool s_limitState[NUM_AXES] = {false};

static volatile uint8_t s_estopCount = 0;
static volatile bool s_hwEstopState = false;

// Pending event notification (set in ISR/tick, printed safely in main loop)
static volatile bool s_pendingEvent = false;
static volatile ErrorCode s_pendingErr = ERR_NONE;
static volatile int8_t s_pendingAxis = -1;

// Comms watchdog & non-blocking dwell
static volatile uint32_t s_lastCommMs = 0;
static bool s_dwellActive = false;
static uint32_t s_dwellEndMs = 0;

void safetyInit() {
  s_state = STATE_IDLE;
  s_error = ERR_NONE;
  s_errorAxis = -1;
  s_homedMask = 0;
  s_pendingEvent = false;
  s_dwellActive = false;
  s_lastCommMs = millis();

  for (int i = 0; i < NUM_AXES; i++) {
    s_limitCount[i] = 0;
    s_limitState[i] = false;
  }

#if BOARD_HAS_HW_ESTOP && defined(HW_ESTOP_PIN)
  pinMode(HW_ESTOP_PIN, INPUT_PULLUP);
#endif
}

void safetyResetCommTimer() {
  s_lastCommMs = millis();
}

RobotState safetyGetState() {
  return s_state;
}

void safetySetState(RobotState state) {
  s_state = state;
}

const char *safetyGetStateName(RobotState state) {
  switch (state) {
    case STATE_IDLE:   return "IDLE";
    case STATE_MOVING: return "MOVING";
    case STATE_HOMING: return "HOMING";
    case STATE_DWELL:  return "DWELL";
    case STATE_ESTOP:  return "ESTOP";
    case STATE_FAULT:  return "FAULT";
    default:           return "UNKNOWN";
  }
}

ErrorCode safetyGetError() {
  return s_error;
}

int8_t safetyGetErrorAxis() {
  return s_errorAxis;
}

const char *safetyGetErrorName(ErrorCode err) {
  switch (err) {
    case ERR_NONE:         return "NONE";
    case ERR_ESTOP_SW:     return "ESTOP_SW";
    case ERR_ESTOP_HW:     return "ESTOP_HW";
    case ERR_HARD_LIMIT:   return "HARD_LIMIT";
    case ERR_HOME_TIMEOUT: return "HOME_TIMEOUT";
    case ERR_COMM_TIMEOUT: return "COMM_TIMEOUT";
    case ERR_NOT_HOMED:    return "NOT_HOMED";
    default:               return "UNKNOWN";
  }
}

uint8_t safetyGetHomedMask() {
  return s_homedMask;
}

void safetySetAxisHomed(int axis, bool homed) {
  if (axis < 0 || axis >= NUM_AXES) return;
  if (homed) {
    s_homedMask |= (1U << axis);
  } else {
    s_homedMask &= ~(1U << axis);
  }
}

void safetyClearAllHomed() {
  s_homedMask = 0;
}

bool safetyIsAllHomed() {
  return s_homedMask == ((1U << NUM_AXES) - 1U);
}

static void latchEventFromAnyContext(ErrorCode reason, int8_t axis) {
  s_error = reason;
  s_errorAxis = axis;
  s_pendingErr = reason;
  s_pendingAxis = axis;
  s_pendingEvent = true;
}

void safetyTriggerEstop(ErrorCode reason) {
  s_state = STATE_ESTOP;
  s_dwellActive = false;
  motionStopImmediate();
  // Keep motor Enable (holding torque) ON so the arm stops in place instead of dropping under gravity!
  latchEventFromAnyContext(reason, -1);
}

void safetyTriggerFault(ErrorCode reason, int8_t axis) {
  if (s_state == STATE_ESTOP) return;
  s_state = STATE_FAULT;
  s_dwellActive = false;
  motionStopImmediate();
  latchEventFromAnyContext(reason, axis);
}

bool safetyClearEstopOrFault() {
  if (safetyIsHwEstopPressed()) {
    return false;
  }
  s_error = ERR_NONE;
  s_errorAxis = -1;
  s_pendingEvent = false;
  s_state = STATE_IDLE;
  s_lastCommMs = millis();
  return true;
}

bool safetyIsHwEstopPressed() {
#if BOARD_HAS_HW_ESTOP
  return s_hwEstopState;
#else
  return false;
#endif
}

bool safetyIsLimitTriggered(int axis) {
  if (axis < 0 || axis >= NUM_AXES) return false;
  return s_limitState[axis];
}

void safetyTick1kHz(const bool rawLimitTriggered[NUM_AXES], bool rawHwEstopPressed) {
  // 1. Debounce all 6 limit sensors
  for (int i = 0; i < NUM_AXES; i++) {
    if (rawLimitTriggered[i]) {
      if (s_limitCount[i] < DEFAULT_LIMIT_DEBOUNCE_MS) {
        s_limitCount[i]++;
      }
      if (s_limitCount[i] >= DEFAULT_LIMIT_DEBOUNCE_MS) {
        s_limitState[i] = true;
      }
    } else {
      if (s_limitCount[i] > 0) {
        s_limitCount[i]--;
      }
      if (s_limitCount[i] == 0) {
        s_limitState[i] = false;
      }
    }
  }

  // 2. Debounce optional hardware E-stop pin
#if BOARD_HAS_HW_ESTOP
  if (rawHwEstopPressed) {
    if (s_estopCount < DEFAULT_ESTOP_DEBOUNCE_MS) {
      s_estopCount++;
    }
    if (s_estopCount >= DEFAULT_ESTOP_DEBOUNCE_MS && !s_hwEstopState) {
      s_hwEstopState = true;
      safetyTriggerEstop(ERR_ESTOP_HW);
    }
  } else {
    if (s_estopCount > 0) {
      s_estopCount--;
    }
    if (s_estopCount == 0) {
      s_hwEstopState = false;
    }
  }
#else
  (void)rawHwEstopPressed;
#endif

  // 3. Optional communications heartbeat watchdog (only active when commTimeoutMs > 0 and moving/enabled)
  if (g_config.commTimeoutMs > 0UL && motionAreMotorsEnabled() &&
      (s_state == STATE_MOVING || s_state == STATE_HOMING)) {
    if ((uint32_t)(millis() - s_lastCommMs) >= g_config.commTimeoutMs) {
      safetyTriggerFault(ERR_COMM_TIMEOUT, -1);
    }
  }
}

void safetyConsumePendingEvents(Print &out) {
  if (!s_pendingEvent) return;

  noInterrupts();
  ErrorCode err = s_pendingErr;
  int8_t axis = s_pendingAxis;
  s_pendingEvent = false;
  interrupts();

  out.print("ERR:");
  if (err == ERR_ESTOP_SW || err == ERR_ESTOP_HW) {
    out.print("ESTOP_TRIGGERED:");
  }
  out.print(safetyGetErrorName(err));
  if (axis >= 0) {
    out.print("_J");
    out.print(axis + 1);
  }
  out.println();
}

void safetyStartDwell(uint32_t durationMs) {
  if (durationMs == 0UL) return;
  s_dwellActive = true;
  s_dwellEndMs = millis() + durationMs;
  if (s_state == STATE_IDLE) {
    s_state = STATE_DWELL;
  }
}

bool safetyIsDwellActive() {
  return s_dwellActive;
}

void safetyCancelDwell() {
  s_dwellActive = false;
  if (s_state == STATE_DWELL) {
    s_state = STATE_IDLE;
  }
}

void safetyUpdate(Print &out) {
  safetyConsumePendingEvents(out);

  if (s_dwellActive && (int32_t)(millis() - s_dwellEndMs) >= 0) {
    s_dwellActive = false;
    if (s_state == STATE_DWELL) {
      s_state = STATE_IDLE;
    }
    out.println("OK:DWELL_DONE");
  }
}
