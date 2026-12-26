/**
 * LAKRobo6 6-DOF Stepper Controller Firmware (Multi-MCU: STM32F103 / STM32F407)
 * Architecture:
 *   - include/board_config.h + include/boards/*.h  : MCU pinout & timer/clock profiles
 *   - src/hal/hal_mcu.*                            : Clock, fast BSRR GPIO, IWDG, Flash HAL
 *   - src/config_store/config_store.*              : Runtime config + CRC32 Flash persistence
 *   - src/safety/safety_manager.*                  : State machine, debounced limits, E-stop, WDG
 *   - src/motion/motion_engine.*                   : Coordinated Bresenham + trapezoidal accel/decel
 *   - src/homing/homing_controller.*               : Multi-stage homing with strict timeout fault
 *   - src/protocol/protocol_parser.*               : Zero-heap serial protocol ($MJ, $CFG, G/M-code)
 */
#include <Arduino.h>
#include "config.h"
#include "board_config.h"
#include "hal/hal_mcu.h"
#include "config_store/config_store.h"
#include "safety/safety_manager.h"
#include "motion/motion_engine.h"
#include "homing/homing_controller.h"
#include "gripper/gripper_servo.h"
#include "protocol/protocol_parser.h"

#ifdef USBCON
#define SerialPort SerialUSB
#else
#define SerialPort Serial
#endif

static uint32_t s_lastBlinkMs = 0;
static bool s_ledState = false;

static void updateStatusLed() {
  uint32_t period = 300UL;
  if (!halIsHseClockOk()) {
    period = 80UL;     // Fast blink: HSE crystal fallback to HSI
  } else {
    RobotState st = safetyGetState();
    if (st == STATE_ESTOP || st == STATE_FAULT) {
      period = 100UL;  // Rapid blink: E-stop or fault latched
    } else if (st == STATE_HOMING) {
      period = 180UL;  // Medium-fast blink: homing
    } else if (st == STATE_MOVING) {
      period = 500UL;  // Slow-medium blink: executing motion
    }
  }

  uint32_t now = millis();
  if ((uint32_t)(now - s_lastBlinkMs) >= period) {
    s_lastBlinkMs = now;
    s_ledState = !s_ledState;
    halStatusLedWrite(s_ledState);
  }
}

void setup() {
  halReleaseJtagPins();
  halUsbSoftReenum();
  halStatusLedInit();

  bool cfgLoaded = configLoadFromFlash();
  safetyInit();
  motionInit();
  gripperInit();
  homingInit();
  protocolInit();

  SerialPort.begin(SERIAL_BAUD);
  uint32_t tUsb = millis();
  while (!SerialPort && ((uint32_t)(millis() - tUsb) < 1200UL)) {
    delay(10);
  }

  SerialPort.print(FW_NAME);
  SerialPort.print(' ');
  SerialPort.print(LAK_BOARD_NAME);
  SerialPort.print(" READY (FW ");
  SerialPort.print(FW_VERSION);
  SerialPort.print(cfgLoaded ? ", CFG=FLASH" : ", CFG=DEFAULT");
  SerialPort.println(')');

  // Start independent hardware watchdog after boot init completes
  halWatchdogInit(DEFAULT_WATCHDOG_TMO_MS);
}

void loop() {
  halWatchdogFeed();
  updateStatusLed();
  safetyUpdate(SerialPort);
  motionUpdateState();
  gripperUpdate();
  homingUpdate(SerialPort);
  protocolUpdate(SerialPort);
  protocolPollSerial(SerialPort);
}
