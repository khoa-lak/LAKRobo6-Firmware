#ifndef LAKROBO6_GRIPPER_SERVO_H
#define LAKROBO6_GRIPPER_SERVO_H

#include <stdint.h>

// Linkage kinematics curve modes for rotary-to-linear servo grippers
enum GripperLinkageMode : uint8_t {
  GRIP_MODE_4BAR_ARCSIN = 0, // 90 deg 4-bar crank-linkage: W = Wmax * sin(phi) -> u = (2/pi)*asin(r)
  GRIP_MODE_4BAR_ARCCOS = 1, // 90 deg 4-bar crank-linkage: W = Wmax * (1 - cos(phi)) -> u = (2/pi)*acos(1-r)
  GRIP_MODE_3POINT_CAL  = 2, // Exact monotone PCHIP curve through calibrated (0mm, 50% mid, Max mm) pulses
  GRIP_MODE_LINEAR      = 3  // Linear rack-and-pinion: u = r
};

// Initializes TIM1_CH3N 50 Hz hardware PWM (1 us resolution, OC3PE preload) on PE12 for Futaba S3003.
void gripperInit();

// Non-blocking 1 kHz smooth pulse slew updater (call in main superloop to prevent 5V brownout & linkage slam).
void gripperUpdate();

// Sets gripper jaw opening in millimeters [0 .. g_config.gripperMaxMm] using active 4-bar linkage kinematics.
void gripperSetMm(float widthMm);

// Sets raw servo pulse width in microseconds [400 .. 2600] directly on PE12 (used for live angle/endpoint finder).
void gripperSetPulseUs(uint16_t pulseUs, bool immediate = false);

// Stops 50 Hz PWM output on PE12 (drives pin LOW so S3003 motor relaxes / stops holding torque).
void gripperRelease();

// Recomputes target pulse width from current mm after $CFG,GRIP changes (if currently active).
void gripperApplyConfig();

// Getters for M114 / S live status telemetry.
float gripperGetCurrentMm();
uint16_t gripperGetCurrentPulseUs();
uint16_t gripperGetTargetPulseUs();
bool gripperIsActive();

#endif // LAKROBO6_GRIPPER_SERVO_H
