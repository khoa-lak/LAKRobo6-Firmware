#ifndef LAKROBO6_MOTION_ENGINE_H
#define LAKROBO6_MOTION_ENGINE_H

#include <stdint.h>
#include "config.h"

enum MotionStopMode : uint8_t {
  LIMIT_STOP_NONE = 0,
  LIMIT_STOP_ON_TRIGGER = 1,
  LIMIT_STOP_ON_CLEAR = 2
};

void motionInit();
void motionApplyPolarityConfig();

void motionSetMotorsEnabled(bool enabled);
bool motionAreMotorsEnabled();

void motionStopImmediate();
bool motionIsBusy();
bool motionIsAxisBusy(int axis);

long motionGetCurrentSteps(int axis);
void motionSetCurrentSteps(int axis, long steps);
float motionGetCurrentDeg(int axis);
float motionGetPlannedDeg(int axis);
long motionDegToStepsClamped(int axis, float deg);
float motionStepsToDeg(int axis, long steps);

bool motionIsQueueFull();
uint8_t motionGetQueueCount();

// Coordinated 6-axis Bresenham move enqueued into 16-block lookahead velocity-blending planner
bool motionStartCoordinatedDeg(const float targetDeg[NUM_AXES], float speedFeedPct, bool &anyMovedOut);

// Single-axis jog used by the homing state machine
void motionStartSingleAxis(int axis, int8_t dirSign, float speedStepsPerSec,
                           int32_t stepsCount, MotionStopMode stopMode);

// Called in loop() to transition STATE_MOVING -> STATE_IDLE cleanly
void motionUpdateState();

// Raw (undebounced) limit reader used only by M119 diagnostics / init
bool motionReadRawLimitTriggered(int axis);

#endif // LAKROBO6_MOTION_ENGINE_H
