#ifndef LAKROBO6_CONFIG_STORE_H
#define LAKROBO6_CONFIG_STORE_H

#include <stdint.h>
#include "config.h"

struct RobotConfig {
  uint32_t magic;
  uint16_t version;
  uint16_t size;

  float stepsPerDeg[NUM_AXES];
  float axisMaxSpeed[NUM_AXES];
  float axisAccel[NUM_AXES];
  float jointMinDeg[NUM_AXES];
  float jointMaxDeg[NUM_AXES];

  uint8_t dirInvert[NUM_AXES];
  uint8_t limitInvert[NUM_AXES];
  int8_t  homeDir[NUM_AXES];
  uint8_t homeOrder[NUM_AXES];

  uint8_t enActiveLevel;
  uint8_t limitActiveState;
  uint8_t hardLimitsEnabled;
  uint8_t requireHome;

  float    homeBackoffDeg[NUM_AXES];
  uint32_t homeBackoffTimeoutMs;
  uint32_t homeSeekTimeoutMs;
  float    homeSpeedPct;

  float    maxStepsLimit;
  float    motorAccel;
  uint32_t commTimeoutMs;

  // Futaba S3003 Servo Gripper calibration (PE12, 50 Hz PWM, 4-bar linkage kinematics)
  uint16_t gripperCloseUs;
  uint16_t gripperOpenUs;
  uint16_t gripperMidUs;
  uint8_t  gripperLinkageMode;
  uint8_t  gripperReservedPad;
  float    gripperMaxMm;

  uint32_t crc32;
};

extern RobotConfig g_config;

void configLoadDefaults(RobotConfig &cfg);
bool configLoadFromFlash();
bool configSaveToFlash();
void configResetToDefaults();
uint32_t configComputeCrc(const RobotConfig &cfg);

#endif // LAKROBO6_CONFIG_STORE_H
