/**
 * Standalone USB CDC Smoke Test (Multi-MCU: STM32F103VET6 / STM32F407VET6 / STM32F407VGT6)
 * Reuses shared HAL clock, USB re-enumeration, and status LED helpers.
 */
#include <Arduino.h>
#include "board_config.h"
#include "hal/hal_mcu.h"

#ifdef USBCON
#define SerialPort SerialUSB
#else
#define SerialPort Serial
#endif

static uint32_t s_lastBlink = 0;
static uint32_t s_lastPing = 0;
static bool s_led = false;

void setup() {
  halStatusLedInit();
  halUsbSoftReenum();
  SerialPort.begin(115200);
}

void loop() {
  uint32_t now = millis();
  uint32_t period = halIsHseClockOk() ? 300UL : 80UL;

  if ((uint32_t)(now - s_lastBlink) >= period) {
    s_lastBlink = now;
    s_led = !s_led;
    halStatusLedWrite(s_led);
  }

  if (SerialPort && ((uint32_t)(now - s_lastPing) >= 2000UL)) {
    s_lastPing = now;
    SerialPort.print("TEST_USB_");
    SerialPort.print(LAK_BOARD_NAME);
    SerialPort.println("_OK");
  }

  while (SerialPort.available()) {
    SerialPort.write(SerialPort.read());
  }
}
