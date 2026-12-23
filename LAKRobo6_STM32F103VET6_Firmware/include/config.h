#ifndef LAKROBO6_CONFIG_H
#define LAKROBO6_CONFIG_H

#include <stdint.h>

// ============================================================================
// LAKRobo6 Firmware Metadata & Global Defaults
// ============================================================================
#define FW_NAME              "LAKRobo6"
#define FW_VERSION           "2.1.0"
#define PROTOCOL_VERSION     "2"

#define NUM_AXES             6
#define MOTION_QUEUE_SIZE    16        // Power-of-2 lookahead ring buffer (15 blended blocks ahead)
#define SERIAL_BAUD          115200UL
#define CONTROL_TICK_HZ      1000UL   // 1 kHz motion ramp, debounce & safety tick
#define RX_BUFFER_SIZE       192

// Flash config magic & schema version (bump version when RobotConfig layout or defaults change)
#define CONFIG_MAGIC         0x4C414B36UL  // "LAK6"
#define CONFIG_VERSION       2U

// Default motion & safety parameters
#define DEFAULT_MAX_SPEED_STEPS_S     2000.0f
#define DEFAULT_AXIS_ACCEL_STEPS_S2   2500.0f
#define DEFAULT_MAX_STEPS_LIMIT       4000.0f
#define DEFAULT_MIN_STEP_SPEED_S      40.0f
#define DEFAULT_HOME_SPEED_PCT        30.0f
#define DEFAULT_HOME_BACKOFF_DEG      2.0f
#define DEFAULT_HOME_BACKOFF_TMO_MS   4000UL
#define DEFAULT_HOME_SEEK_TMO_MS      25000UL
#define DEFAULT_HOME_TOUCH_TMO_MS     6000UL
#define DEFAULT_LIMIT_DEBOUNCE_MS     5U
#define DEFAULT_ESTOP_DEBOUNCE_MS     10U
#define DEFAULT_WATCHDOG_TMO_MS       3000UL

// Speed scaling bounds (percentage of axisMaxSpeed)
#define SPEED_FEED_MIN_PCT            5.0f
#define SPEED_FEED_MAX_PCT            300.0f
#define SPEED_FEED_DEFAULT_PCT        100.0f

#endif // LAKROBO6_CONFIG_H
