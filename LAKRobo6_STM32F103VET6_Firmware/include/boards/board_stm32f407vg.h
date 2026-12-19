#ifndef BOARD_STM32F407VG_H
#define BOARD_STM32F407VG_H

#include <Arduino.h>

// ============================================================================
// LAKRobo6 Hardware Profile: STM32F407VGT6 (ARM Cortex-M4F, 168 MHz, 1 MB Flash)
// Compatible with STM32F407 Discovery-class boards.
// NOTE: Adjust STEP/DIR/EN/LIMIT pins below to match your PCB layout.
// ============================================================================
#define LAK_BOARD_NAME          "STM32F407VGT6"
#define MCU_FAMILY_STR          "STM32F4xx"
#define BOARD_CPU_MHZ           168UL
#define BOARD_HAS_FPU           1

// --- Clock & USB Configuration ---
#ifndef BOARD_HSE_HZ
  #define BOARD_HSE_HZ          8000000UL
#endif
#define BOARD_USB_SOFT_REENUM   0
#define BOARD_RELEASE_JTAG_PINS 0

// --- Status LED (PD12 green LED on STM32F407 Discovery, active HIGH) ---
#ifndef STATUS_LED_PIN
  #define STATUS_LED_PIN        PD12
#endif
#ifndef STATUS_LED_ACTIVE_HIGH
  #define STATUS_LED_ACTIVE_HIGH 1
#endif

// --- Step Timer ---
#define STEP_TIMER_INSTANCE     TIM2
#define STEP_TIMER_HZ           50000UL
#define STEP_PULSE_US           3U

// --- Persistent Flash Config (Sector 11 = 128 KB at 0x080E0000 on 1 MB F407VG) ---
#define CONFIG_FLASH_ADDR       0x080E0000UL
#define CONFIG_FLASH_SECTOR     FLASH_SECTOR_11

// --- Optional Hardware E-Stop Input ---
#define BOARD_HAS_HW_ESTOP      0

// --- 6 Limit / Sensor Inputs ---
#define LIMIT1 PE6
#define LIMIT2 PE5
#define LIMIT3 PE4
#define LIMIT4 PE3
#define LIMIT5 PE2
#define LIMIT6 PE1

// --- 3 Shared Enable Pins ---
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

#endif // BOARD_STM32F407VG_H
