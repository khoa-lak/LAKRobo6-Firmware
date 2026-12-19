#ifndef LAKROBO6_SAFETY_MANAGER_H
#define LAKROBO6_SAFETY_MANAGER_H

#include <stdint.h>
#include "config.h"

enum RobotState : uint8_t {
  STATE_IDLE = 0,
  STATE_MOVING,
  STATE_HOMING,
  STATE_DWELL,
  STATE_ESTOP,
  STATE_FAULT
};

enum ErrorCode : uint8_t {
  ERR_NONE = 0,
  ERR_ESTOP_SW,
  ERR_ESTOP_HW,
  ERR_HARD_LIMIT,
  ERR_HOME_TIMEOUT,
  ERR_COMM_TIMEOUT,
  ERR_NOT_HOMED
};

void safetyInit();
void safetyResetCommTimer();

RobotState safetyGetState();
void safetySetState(RobotState state);
const char *safetyGetStateName(RobotState state);

ErrorCode safetyGetError();
int8_t safetyGetErrorAxis();
const char *safetyGetErrorName(ErrorCode err);

uint8_t safetyGetHomedMask();
void safetySetAxisHomed(int axis, bool homed);
void safetyClearAllHomed();
bool safetyIsAllHomed();

// Software & hardware E-stop control
void safetyTriggerEstop(ErrorCode reason);
void safetyTriggerFault(ErrorCode reason, int8_t axis = -1);
bool safetyClearEstopOrFault();
bool safetyIsHwEstopPressed();

// Debounced limit sensor API (updated at 1 kHz inside control tick)
void safetyTick1kHz(const bool rawLimitTriggered[NUM_AXES], bool rawHwEstopPressed);
bool safetyIsLimitTriggered(int axis);
void safetyConsumePendingEvents(Print &out);

// Non-blocking dwell management
void safetyStartDwell(uint32_t durationMs);
bool safetyIsDwellActive();
void safetyCancelDwell();
void safetyUpdate(Print &out);

#endif // LAKROBO6_SAFETY_MANAGER_H
