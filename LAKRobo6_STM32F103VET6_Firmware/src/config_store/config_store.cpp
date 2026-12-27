#include "config_store.h"
#include "board_config.h"
#include "hal/hal_mcu.h"
#include <stddef.h>

RobotConfig g_config;

uint32_t configComputeCrc(const RobotConfig &cfg) {
  const uint8_t *data = reinterpret_cast<const uint8_t *>(&cfg);
  const size_t len = offsetof(RobotConfig, crc32);
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      if (crc & 1UL) {
        crc = (crc >> 1) ^ 0xEDB88320UL;
      } else {
        crc >>= 1;
      }
    }
  }
  return ~crc;
}

void configLoadDefaults(RobotConfig &cfg) {
  const float defSteps[NUM_AXES] = DEFAULT_STEPS_PER_DEG;
  const uint8_t defDir[NUM_AXES] = DEFAULT_DIR_INVERT;
  const uint8_t defLimInv[NUM_AXES] = DEFAULT_LIMIT_INVERT;
  const int8_t defHomeDir[NUM_AXES] = DEFAULT_HOME_DIR;
  const uint8_t defHomeOrder[NUM_AXES] = DEFAULT_HOME_ORDER;
  const float defMinDeg[NUM_AXES] = DEFAULT_JOINT_MIN_DEG;
  const float defMaxDeg[NUM_AXES] = DEFAULT_JOINT_MAX_DEG;
  const float defBackoff[NUM_AXES] = DEFAULT_HOME_BACKOFF_ARR;

  cfg.magic = CONFIG_MAGIC;
  cfg.version = CONFIG_VERSION;
  cfg.size = sizeof(RobotConfig);

  for (int i = 0; i < NUM_AXES; i++) {
    cfg.stepsPerDeg[i] = defSteps[i];
    cfg.axisMaxSpeed[i] = DEFAULT_MAX_SPEED_STEPS_S;
    cfg.axisAccel[i] = DEFAULT_AXIS_ACCEL_STEPS_S2;
    cfg.jointMinDeg[i] = defMinDeg[i];
    cfg.jointMaxDeg[i] = defMaxDeg[i];
    cfg.dirInvert[i] = defDir[i];
    cfg.limitInvert[i] = defLimInv[i];
    cfg.homeDir[i] = defHomeDir[i];
    cfg.homeOrder[i] = defHomeOrder[i];
    cfg.homeBackoffDeg[i] = defBackoff[i];
  }

  cfg.enActiveLevel = EN_ACTIVE_LEVEL;
  cfg.limitActiveState = LIMIT_ACTIVE_STATE;
  cfg.hardLimitsEnabled = 1;
  cfg.requireHome = 0; // Keep 0 by default for backwards compatibility; enable via $CFG,REQHOME,1

  cfg.homeBackoffTimeoutMs = DEFAULT_HOME_BACKOFF_TMO_MS;
  cfg.homeSeekTimeoutMs = DEFAULT_HOME_SEEK_TMO_MS;
  cfg.homeSpeedPct = DEFAULT_HOME_SPEED_PCT;

  cfg.maxStepsLimit = DEFAULT_MAX_STEPS_LIMIT;
  cfg.motorAccel = DEFAULT_AXIS_ACCEL_STEPS_S2;
  cfg.commTimeoutMs = 0UL; // Disabled by default

  cfg.gripperCloseUs = DEFAULT_GRIPPER_CLOSE_US;
  cfg.gripperOpenUs = DEFAULT_GRIPPER_OPEN_US;
  cfg.gripperMidUs = DEFAULT_GRIPPER_MID_US;
  cfg.gripperLinkageMode = DEFAULT_GRIPPER_LINKAGE_MODE;
  cfg.gripperReservedPad = 0U;
  cfg.gripperMaxMm = DEFAULT_GRIPPER_MAX_MM;

  cfg.crc32 = configComputeCrc(cfg);
}

static bool isConfigValid(const RobotConfig &cfg) {
  if (cfg.magic != CONFIG_MAGIC) return false;
  if (cfg.version != CONFIG_VERSION) return false;
  if (cfg.size != sizeof(RobotConfig)) return false;
  if (cfg.crc32 != configComputeCrc(cfg)) return false;

  for (int i = 0; i < NUM_AXES; i++) {
    if (!(cfg.stepsPerDeg[i] > 0.01f && cfg.stepsPerDeg[i] < 100000.0f)) return false;
    if (!(cfg.axisMaxSpeed[i] >= 10.0f && cfg.axisMaxSpeed[i] <= 100000.0f)) return false;
    if (!(cfg.axisAccel[i] >= 10.0f && cfg.axisAccel[i] <= 500000.0f)) return false;
    if (cfg.jointMinDeg[i] >= cfg.jointMaxDeg[i]) return false;
  }
  if (cfg.gripperCloseUs < GRIPPER_MIN_PULSE_US || cfg.gripperCloseUs > GRIPPER_MAX_PULSE_US) return false;
  if (cfg.gripperOpenUs < GRIPPER_MIN_PULSE_US || cfg.gripperOpenUs > GRIPPER_MAX_PULSE_US) return false;
  if (cfg.gripperLinkageMode > 3U) return false;
  if (!(cfg.gripperMaxMm >= 1.0f && cfg.gripperMaxMm <= 300.0f)) return false;
  return true;
}

bool configLoadFromFlash() {
  RobotConfig loaded;
  if (!halFlashRead(&loaded, sizeof(loaded))) {
    configLoadDefaults(g_config);
    return false;
  }
  if (!isConfigValid(loaded)) {
    configLoadDefaults(g_config);
    return false;
  }
  g_config = loaded;
  return true;
}

bool configSaveToFlash() {
  g_config.magic = CONFIG_MAGIC;
  g_config.version = CONFIG_VERSION;
  g_config.size = sizeof(RobotConfig);
  g_config.crc32 = configComputeCrc(g_config);
  return halFlashWrite(&g_config, sizeof(g_config));
}

void configResetToDefaults() {
  configLoadDefaults(g_config);
}
