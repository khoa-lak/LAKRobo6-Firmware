#ifndef LAKROBO6_CONFIG_H
#define LAKROBO6_CONFIG_H

#include <stdint.h>

// ============================================================================
// LAKRobo6 Firmware Metadata & Global Defaults
// ============================================================================
#define FW_NAME              "LAKRobo6"
#define FW_VERSION           "2.2.0"
#define PROTOCOL_VERSION     "2"

#define NUM_AXES             6
#define MOTION_QUEUE_SIZE    16        // Power-of-2 lookahead ring buffer (15 blended blocks ahead)
#define SERIAL_BAUD          115200UL
#define CONTROL_TICK_HZ      1000UL   // 1 kHz motion ramp, debounce & safety tick
#define RX_BUFFER_SIZE       192

// Flash config magic & schema version (bump version when RobotConfig layout or defaults change)
#define CONFIG_MAGIC         0x4C414B36UL  // "LAK6"
#define CONFIG_VERSION       5U

// Futaba S3003 50 Hz Servo Gripper on PE12 (TIM1_CH3N, 4-bar parallel linkage, 90 deg = 1000 us throw, 0 - 60 mm)
#define GRIPPER_MIN_PULSE_US          400
#define GRIPPER_MAX_PULSE_US          2600
#define DEFAULT_GRIPPER_CLOSE_US      550U    // ~4.5 deg (near 0 deg end of S3003 500..2500 us range)
#define DEFAULT_GRIPPER_OPEN_US       1550U   // ~94.5 deg (exact 90 deg = 1000 us sweep from Close)
#define DEFAULT_GRIPPER_MID_US        883U    // 30mm midpoint for 4-bar sin linkage (arcsin(0.5) = 30 deg)
#define DEFAULT_GRIPPER_LINKAGE_MODE  0U      // 0 = 4-bar arcsin, 1 = 4-bar arccos, 2 = 3-point cal, 3 = linear
#define DEFAULT_GRIPPER_MAX_MM        60.0f

// Default motion & safety parameters
#define DEFAULT_MAX_SPEED_STEPS_S     2000.0f
#define DEFAULT_AXIS_ACCEL_STEPS_S2   2500.0f
#define DEFAULT_MAX_STEPS_LIMIT       4000.0f
#define DEFAULT_MIN_STEP_SPEED_S      40.0f
#define DEFAULT_HOME_SPEED_PCT        30.0f
#define DEFAULT_HOME_BACKOFF_DEG      2.0f
#define DEFAULT_HOME_BACKOFF_ARR      { 2.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f }
#define DEFAULT_HOME_CLEAR_DEG        2.0f
#define DEFAULT_HOME_BACKOFF_TMO_MS   6000UL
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
