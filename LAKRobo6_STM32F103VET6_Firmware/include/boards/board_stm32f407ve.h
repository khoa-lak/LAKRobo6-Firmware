#ifndef BOARD_STM32F407VE_H
#define BOARD_STM32F407VE_H

#include <Arduino.h>

// ============================================================================
// LAKRobo6 Hardware Profile: STM32F407VET6 (ARM Cortex-M4F, 168 MHz, 512 KB Flash)
// NOTE: Adjust STEP/DIR/EN/LIMIT pins below to match your STM32F407 PCB layout
// before powering motors.
// ============================================================================
#define LAK_BOARD_NAME          "STM32F407VET6"
#define MCU_FAMILY_STR          "STM32F4xx"
#define BOARD_CPU_MHZ           168UL
#define BOARD_HAS_FPU           1

// --- Clock & USB Configuration ---
// Default 8 MHz crystal (common on STM32F407VET6 Black boards). Override via
// build_flags (-DBOARD_HSE_HZ=25000000UL) if your board uses a 25 MHz crystal.
#ifndef BOARD_HSE_HZ
  #define BOARD_HSE_HZ          8000000UL
#endif
#define BOARD_USB_SOFT_REENUM   0   // OTG_FS handles D+ pull-up internally
#define BOARD_RELEASE_JTAG_PINS 0   // STM32F4 uses GPIO alternate-function muxing

// --- Status LED (PA6 on typical STM32F407VET6 Black board, active LOW) ---
#ifndef STATUS_LED_PIN
  #define STATUS_LED_PIN        PA6
#endif
#ifndef STATUS_LED_ACTIVE_HIGH
  #define STATUS_LED_ACTIVE_HIGH 0
#endif

// --- Step Timer (TIM2 is 32-bit on F407, 84 MHz APB1 timer clock) ---
#define STEP_TIMER_INSTANCE     TIM2
#define STEP_TIMER_HZ           50000UL
#define STEP_PULSE_US           3U

// --- Persistent Flash Config (Sector 7 = 128 KB at 0x08060000 on 512 KB F407VE) ---
#define CONFIG_FLASH_ADDR       0x08060000UL
#define CONFIG_FLASH_SECTOR     FLASH_SECTOR_7

// --- Optional Hardware E-Stop Input (enable & set pin if wired) ---
#define BOARD_HAS_HW_ESTOP      0
// #define HW_ESTOP_PIN         PB0
// #define HW_ESTOP_ACTIVE_LOW  1

// --- 6 Limit / Sensor Inputs ---
#define LIMIT1 PE6
#define LIMIT2 PE5
#define LIMIT3 PE4
#define LIMIT4 PE3
#define LIMIT5 PE2
#define LIMIT6 PE1

// --- 3 Shared Enable Pins (change NUM_EN_GROUPS to 6 for individual EN pins) ---
#define NUM_EN_GROUPS 3
#define EN_PAIR_1_2   PB4
#define EN_PAIR_3_4   PD0
#define EN_PAIR_5_6   PC9

#define EN_GROUP_PIN_LIST { EN_PAIR_1_2, EN_PAIR_3_4, EN_PAIR_5_6 }

// --- 6 Stepper Outputs (DIR - STEP) ---
#define DIR1   PB8
#define STEP1  PB5
#define EN1    EN_PAIR_1_2

#define DIR2   PE0
#define STEP2  PB9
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

// --- Default Kinematics / Steps-per-degree (1/16 microstep = 3200 steps/rev) ---
#define DEFAULT_STEPS_PER_DEG   { 56.8889f, 177.7778f, 160.8889f, 35.5556f, 35.5556f, 88.8889f }
#define DEFAULT_DIR_INVERT      { 0, 0, 0, 0, 0, 0 }
#define DEFAULT_LIMIT_INVERT    { 0, 0, 0, 0, 0, 0 }
#define DEFAULT_HOME_DIR        { 1, -1, 1, -1, 1, -1 }
#define DEFAULT_HOME_ORDER      { 2, 1, 5, 4, 3, 0 }
#define DEFAULT_JOINT_MIN_DEG   { -300.0f,   0.0f, -200.0f, -180.0f, -300.0f, -180.0f }
#define DEFAULT_JOINT_MAX_DEG   {    0.0f, 130.0f,    0.0f,  180.0f,    0.0f,  180.0f }

#endif // BOARD_STM32F407VE_H
