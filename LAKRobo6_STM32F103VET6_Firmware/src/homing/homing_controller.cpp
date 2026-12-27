#include "homing_controller.h"
#include "config.h"
#include "board_config.h"
#include "config_store/config_store.h"
#include "motion/motion_engine.h"
#include "safety/safety_manager.h"

enum HomeState : uint8_t {
  HOME_IDLE = 0,
  HOME_SEEK,
  HOME_BACKOFF,
  HOME_CLEAR,
  HOME_TOUCH,
  HOME_POST_OFFSET
};

static HomeState s_homeState = HOME_IDLE;
static int s_homeStepIdx = 0;
static uint32_t s_phaseStartMs = 0;
static float s_feedScale = 1.0f;
static float s_seekSpeed = 300.0f;
static float s_backoffSpeed = 150.0f;
static float s_touchSpeed = 75.0f;

void homingInit() {
  s_homeState = HOME_IDLE;
  s_homeStepIdx = 0;
}

bool homingIsActive() {
  return s_homeState != HOME_IDLE;
}

void homingCancel() {
  if (s_homeState != HOME_IDLE) {
    s_homeState = HOME_IDLE;
    motionStopImmediate();
    if (safetyGetState() == STATE_HOMING) {
      safetySetState(STATE_IDLE);
    }
  }
}

static void beginHomeStep(int stepIdx, Print &out) {
  if (stepIdx >= NUM_AXES) {
    s_homeState = HOME_IDLE;
    safetySetState(STATE_IDLE);
    out.println("OK:HOMED");
    return;
  }

  s_homeStepIdx = stepIdx;
  int axis = g_config.homeOrder[s_homeStepIdx];
  if (axis < 0 || axis >= NUM_AXES) {
    s_homeState = HOME_IDLE;
    safetyTriggerFault(ERR_HOME_TIMEOUT, -1);
    return;
  }

  float hardCap = min(g_config.maxStepsLimit, (float)(STEP_TIMER_HZ - 1000UL));
  float hScale = constrain(g_config.homeSpeedPct, SPEED_FEED_MIN_PCT, 100.0f) / 100.0f;
  s_seekSpeed = constrain(g_config.axisMaxSpeed[axis] * s_feedScale * hScale, 50.0f, hardCap);
  s_backoffSpeed = constrain(s_seekSpeed * 0.50f, 50.0f, s_seekSpeed);
  s_touchSpeed = constrain(s_seekSpeed * 0.25f, 40.0f, s_seekSpeed);

  s_phaseStartMs = millis();
  safetySetAxisHomed(axis, false);

  out.print("INFO:HOMING_J");
  out.println(axis + 1);

  if (safetyIsLimitTriggered(axis)) {
    // Already sitting on the switch -> go straight to backoff
    s_homeState = HOME_BACKOFF;
    motionStartSingleAxis(axis, (int8_t)(-g_config.homeDir[axis]), s_backoffSpeed, -1, LIMIT_STOP_ON_CLEAR);
  } else {
    s_homeState = HOME_SEEK;
    motionStartSingleAxis(axis, g_config.homeDir[axis], s_seekSpeed, -1, LIMIT_STOP_ON_TRIGGER);
  }
}

void homingStart(float speedFeedPct, Print &out) {
  RobotState st = safetyGetState();
  if (st == STATE_ESTOP) {
    out.println("ERR:ESTOP_ACTIVE_SEND_M999");
    return;
  }
  if (st == STATE_FAULT) {
    out.println("ERR:FAULT_ACTIVE_SEND_M999");
    return;
  }

  safetyCancelDwell();
  motionStopImmediate();
  motionSetMotorsEnabled(true);
  safetySetState(STATE_HOMING);
  s_feedScale = constrain(speedFeedPct, SPEED_FEED_MIN_PCT, SPEED_FEED_MAX_PCT) / 100.0f;

  out.println("INFO:HOMING_START");
  beginHomeStep(0, out);
}

void homingUpdate(Print &out) {
  if (s_homeState == HOME_IDLE) return;

  RobotState st = safetyGetState();
  if (st == STATE_ESTOP || st == STATE_FAULT || !motionAreMotorsEnabled()) {
    s_homeState = HOME_IDLE;
    return;
  }

  const int axis = g_config.homeOrder[s_homeStepIdx];
  const int8_t hDir = g_config.homeDir[axis];
  const uint32_t elapsed = (uint32_t)(millis() - s_phaseStartMs);

  switch (s_homeState) {
    case HOME_SEEK: {
      if (safetyIsLimitTriggered(axis)) {
        s_homeState = HOME_BACKOFF;
        s_phaseStartMs = millis();
        motionStartSingleAxis(axis, (int8_t)(-hDir), s_backoffSpeed, -1, LIMIT_STOP_ON_CLEAR);
      } else if (elapsed > g_config.homeSeekTimeoutMs) {
        s_homeState = HOME_IDLE;
        safetyTriggerFault(ERR_HOME_TIMEOUT, (int8_t)axis);
      }
      break;
    }

    case HOME_BACKOFF: {
      if (!safetyIsLimitTriggered(axis)) {
        long clearSteps = lroundf(DEFAULT_HOME_CLEAR_DEG * g_config.stepsPerDeg[axis]);
        if (clearSteps > 0L) {
          s_homeState = HOME_CLEAR;
          s_phaseStartMs = millis();
          motionStartSingleAxis(axis, (int8_t)(-hDir), s_backoffSpeed, (int32_t)clearSteps, LIMIT_STOP_NONE);
        } else {
          s_homeState = HOME_TOUCH;
          s_phaseStartMs = millis();
          motionStartSingleAxis(axis, hDir, s_touchSpeed, -1, LIMIT_STOP_ON_TRIGGER);
        }
      } else if (elapsed > g_config.homeBackoffTimeoutMs) {
        s_homeState = HOME_IDLE;
        safetyTriggerFault(ERR_HOME_TIMEOUT, (int8_t)axis);
      }
      break;
    }

    case HOME_CLEAR: {
      if (!motionIsAxisBusy(axis)) {
        s_homeState = HOME_TOUCH;
        s_phaseStartMs = millis();
        motionStartSingleAxis(axis, hDir, s_touchSpeed, -1, LIMIT_STOP_ON_TRIGGER);
      } else if (elapsed > g_config.homeBackoffTimeoutMs) {
        s_homeState = HOME_IDLE;
        safetyTriggerFault(ERR_HOME_TIMEOUT, (int8_t)axis);
      }
      break;
    }

    case HOME_TOUCH: {
      if (safetyIsLimitTriggered(axis)) {
        motionStopImmediate();
        motionSetCurrentSteps(axis, 0L); // Switch position is 0 deg
        float postDeg = constrain(g_config.homeBackoffDeg[axis], -120.0f, 120.0f);
        long postSteps = (fabsf(postDeg) > 0.05f) ? lroundf(fabsf(postDeg) * g_config.stepsPerDeg[axis]) : 0L;
        if (postSteps > 0L) {
          int8_t postDir = (postDeg >= 0.0f) ? (int8_t)(-hDir) : (int8_t)(hDir);
          s_homeState = HOME_POST_OFFSET;
          s_phaseStartMs = millis();
          motionStartSingleAxis(axis, postDir, s_backoffSpeed, (int32_t)postSteps, LIMIT_STOP_NONE);
        } else {
          safetySetAxisHomed(axis, true);
          out.print("OK:HOME_J");
          out.println(axis + 1);
          beginHomeStep(s_homeStepIdx + 1, out);
        }
      } else if (elapsed > max(g_config.homeBackoffTimeoutMs, (uint32_t)DEFAULT_HOME_TOUCH_TMO_MS)) {
        s_homeState = HOME_IDLE;
        safetyTriggerFault(ERR_HOME_TIMEOUT, (int8_t)axis);
      }
      break;
    }

    case HOME_POST_OFFSET: {
      if (!motionIsAxisBusy(axis)) {
        // Keep the stepped angle as the initial resting Home angle (do NOT overwrite to 0 deg)
        safetySetAxisHomed(axis, true);
        out.print("OK:HOME_J");
        out.println(axis + 1);
        beginHomeStep(s_homeStepIdx + 1, out);
      } else if (elapsed > max(g_config.homeBackoffTimeoutMs, 15000UL)) {
        s_homeState = HOME_IDLE;
        safetyTriggerFault(ERR_HOME_TIMEOUT, (int8_t)axis);
      }
      break;
    }

    default:
      s_homeState = HOME_IDLE;
      break;
  }
}
