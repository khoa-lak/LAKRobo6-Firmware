#ifndef LAKROBO6_BOARD_CONFIG_H
#define LAKROBO6_BOARD_CONFIG_H

// ============================================================================
// Multi-MCU Board Dispatcher
// Select active board via PlatformIO build_flags (-DBOARD_...)
// Supported targets:
//   - BOARD_STM32F103VE  (STM32F103VET6, 72 MHz, 512 KB Flash)
//   - BOARD_STM32F407VE  (STM32F407VET6, 168 MHz, 512 KB Flash, FPU)
//   - BOARD_STM32F407VG  (STM32F407VGT6, 168 MHz, 1024 KB Flash, FPU)
// ============================================================================

#if defined(BOARD_STM32F103VE)
  #include "boards/board_stm32f103ve.h"
#elif defined(BOARD_STM32F407VE)
  #include "boards/board_stm32f407ve.h"
#elif defined(BOARD_STM32F407VG)
  #include "boards/board_stm32f407vg.h"
#elif defined(STM32F103xE)
  #define BOARD_STM32F103VE 1
  #include "boards/board_stm32f103ve.h"
#elif defined(STM32F407xx)
  #define BOARD_STM32F407VE 1
  #include "boards/board_stm32f407ve.h"
#else
  #error "No supported board selected! Define BOARD_STM32F103VE, BOARD_STM32F407VE, or BOARD_STM32F407VG in platformio.ini."
#endif

// Optional hardware E-stop pin sentinel
#ifndef BOARD_HAS_HW_ESTOP
  #define BOARD_HAS_HW_ESTOP 0
#endif

// Optional USB D+ soft re-enumeration pulse (needed on STM32F103 fixed pull-up boards)
#ifndef BOARD_USB_SOFT_REENUM
  #define BOARD_USB_SOFT_REENUM 0
#endif

// Default status LED polarity (0 = active LOW, 1 = active HIGH)
#ifndef STATUS_LED_ACTIVE_HIGH
  #define STATUS_LED_ACTIVE_HIGH 1
#endif

// Default step pulse minimum HIGH width (microseconds)
#ifndef STEP_PULSE_US
  #define STEP_PULSE_US 3U
#endif

// Default enable grouping (3 shared pairs or 6 individual)
#ifndef NUM_EN_GROUPS
  #define NUM_EN_GROUPS 3
#endif

// Validate step timer rate is divisible or well above 1 kHz control tick
#if STEP_TIMER_HZ < 5000UL
  #error "STEP_TIMER_HZ must be >= 5000 Hz"
#endif

#endif // LAKROBO6_BOARD_CONFIG_H
