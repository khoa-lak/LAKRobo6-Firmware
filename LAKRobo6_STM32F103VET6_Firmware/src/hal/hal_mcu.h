#ifndef LAKROBO6_HAL_MCU_H
#define LAKROBO6_HAL_MCU_H

#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>
#include "board_config.h"

// ============================================================================
// Fast atomic GPIO helper (single-cycle BSRR write / IDR read on STM32)
// ============================================================================
struct FastPin {
  GPIO_TypeDef *port;
  uint32_t setMask;
  uint32_t resetMask;

  void bind(uint8_t arduinoPin) {
    PinName pn = digitalPinToPinName(arduinoPin);
    port = get_GPIO_Port(STM_PORT(pn));
    uint32_t mask = (1UL << STM_PIN(pn));
    setMask = mask;
    resetMask = mask << 16;
  }

  inline void setHigh() const {
    port->BSRR = setMask;
  }

  inline void setLow() const {
    port->BSRR = resetMask;
  }

  inline void write(bool high) const {
    port->BSRR = high ? setMask : resetMask;
  }

  inline bool readHigh() const {
    return (port->IDR & setMask) != 0U;
  }
};

// ============================================================================
// MCU Lifecycle & Peripheral Abstraction
// ============================================================================
bool halIsHseClockOk();
uint32_t halGetSysClockHz();
void halReleaseJtagPins();
void halUsbSoftReenum();
void halStatusLedInit();
void halStatusLedWrite(bool on);

// Independent Watchdog (IWDG) - works across STM32F1/F4 without extra libs
void halWatchdogInit(uint32_t timeoutMs);
void halWatchdogFeed();

// Internal Flash storage for persistent robot config
bool halFlashRead(void *dst, size_t len);
bool halFlashWrite(const void *src, size_t len);

#endif // LAKROBO6_HAL_MCU_H
