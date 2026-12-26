#ifndef BOARD_STM32F103VE_H
#define BOARD_STM32F103VE_H

#include <Arduino.h>

// ============================================================================
// LAKRobo6 Hardware Profile: STM32F103VET6 (ARM Cortex-M3, 72 MHz, 512 KB Flash)
// ============================================================================
#define LAK_BOARD_NAME          "STM32F103VET6"
#define MCU_FAMILY_STR          "STM32F1xx"
#define BOARD_CPU_MHZ           72UL
#define BOARD_HAS_FPU           0

// --- Clock & USB Configuration ---
#define BOARD_HSE_HZ            8000000UL
#define BOARD_USB_SOFT_REENUM   1
#define BOARD_USB_DP_PIN        PA12
#define BOARD_RELEASE_JTAG_PINS 1

// --- Status LED ---
#define STATUS_LED_PIN          PC13
#define STATUS_LED_ACTIVE_HIGH  0   // Typical STM32F103 Blue/Black pill & VET6 LED is active LOW

// --- Step Timer ---
#define STEP_TIMER_INSTANCE     TIM2
#define STEP_TIMER_HZ           25000UL
#define STEP_PULSE_US           3U

// --- Persistent Flash Config (last 2 KB page of 512 KB Flash) ---
#define CONFIG_FLASH_ADDR       0x0807F800UL
#define CONFIG_FLASH_PAGE_SIZE  2048UL

// --- Optional Hardware E-Stop Input (enable & set pin if wired) ---
#define BOARD_HAS_HW_ESTOP      0
// #define HW_ESTOP_PIN         PB0
// #define HW_ESTOP_ACTIVE_LOW  1   // NC switch to GND -> LOW when pressed (break) or HIGH if pulled up

// --- Futaba S3003 Servo Gripper Output (TIM1_CH3N 50Hz Hardware PWM, 0 - 60 mm) ---
#define GRIPPER_SERVO_PIN       PE12

// --- 6 Limit / Sensor Inputs ---
#define LIMIT1 PE6    // Joint 1 sensor
#define LIMIT2 PE5    // Joint 2 sensor
#define LIMIT3 PE4    // Joint 3 sensor
#define LIMIT4 PE3    // Joint 4 sensor
#define LIMIT5 PE2    // Joint 5 sensor
#define LIMIT6 PE1    // Joint 6 sensor

// --- 3 Shared Enable Pins (2 steppers per Enable) ---
#define NUM_EN_GROUPS 3
#define EN_PAIR_1_2   PB4
#define EN_PAIR_3_4   PD0
#define EN_PAIR_5_6   PC9

#define EN_GROUP_PIN_LIST { EN_PAIR_1_2, EN_PAIR_3_4, EN_PAIR_5_6 }

// --- 6 Stepper Outputs (DIR - STEP) ---
#define DIR1   PE0
#define STEP1  PB9
#define EN1    EN_PAIR_1_2

#define DIR2   PB8
#define STEP2  PB5
#define EN2    EN_PAIR_1_2

#define DIR3   PD4
#define STEP3  PD3
#define EN3    EN_PAIR_3_4

#define DIR4   PD2
#define STEP4  PD1
#define EN4    EN_PAIR_3_4

#define DIR5   PC12
#define STEP5  PC11
#define EN5    EN_PAIR_5_6

#define DIR6   PC10
#define STEP6  PA15
#define EN6    EN_PAIR_5_6

// --- Driver & Sensor Polarity Defaults ---
#define EN_ACTIVE_LEVEL         LOW
#define EN_INACTIVE_LEVEL       HIGH
#define LIMIT_INPUT_MODE        INPUT_PULLUP
#define LIMIT_ACTIVE_STATE      LOW

// --- Default Kinematics / Steps-per-degree (J2 DRV8825 1/32 = 6400*51/360 = 906.6667; others A4988 1/16 = 3200) ---
#define DEFAULT_STEPS_PER_DEG   { 42.9333f, 906.6667f, 410.1587f, 38.8889f, 35.5556f, 121.7778f }
#define DEFAULT_DIR_INVERT      { 1, 0, 0, 0, 0, 0 }
#define DEFAULT_LIMIT_INVERT    { 1, 0, 0, 0, 0, 0 }

// Default homing direction per axis: +1 for J1/J3/J5 (range [-max..0]), -1 for J2/J4/J6
#define DEFAULT_HOME_DIR        { 1, -1, 1, -1, 1, -1 }
// Default homing sequence: J2, J3, J6, J5, J4, J1 (0-indexed)
#define DEFAULT_HOME_ORDER      { 1, 2, 5, 4, 3, 0 }

// Wide +-360 software joint limits on MCU (exact DH joint limits enforced by PC Studio)
#define DEFAULT_JOINT_MIN_DEG   { -360.0f, -360.0f, -360.0f, -360.0f, -360.0f, -360.0f }
#define DEFAULT_JOINT_MAX_DEG   {  360.0f,  360.0f,  360.0f,  360.0f,  360.0f,  360.0f }

#endif // BOARD_STM32F103VE_H
