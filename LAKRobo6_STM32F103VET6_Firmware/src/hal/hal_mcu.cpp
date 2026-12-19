#include "hal_mcu.h"
#include <string.h>

static bool s_hseClockOk = false;

bool halIsHseClockOk() {
  return s_hseClockOk;
}

uint32_t halGetSysClockHz() {
  return HAL_RCC_GetSysClockFreq();
}

// ============================================================================
// System Clock Configuration (STM32F1xx & STM32F4xx)
// ============================================================================
#if defined(STM32F1xx)

extern "C" void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {};

  // External 8 MHz crystal (HSE) -> 72 MHz SYSCLK & 48 MHz USB CDC clock
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    // Fallback to internal HSI (48 MHz SYSCLK & 48 MHz USB clock)
    s_hseClockOk = false;
    RCC_OscInitStruct = {};
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSEState = RCC_HSE_OFF;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
    HAL_RCC_OscConfig(&RCC_OscInitStruct);

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1);

    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
    PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL;
    HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit);
    return;
  }

  s_hseClockOk = true;

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2);

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5; // 72 / 1.5 = 48 MHz
  HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit);
}

#elif defined(STM32F4xx)

extern "C" void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  // Supports 8 MHz, 12 MHz, 16 MHz, or 25 MHz crystal via BOARD_HSE_HZ -> 168 MHz SYSCLK, 48 MHz USB
  const uint32_t pllM = (BOARD_HSE_HZ / 1000000UL);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = pllM;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2; // 336 / 2 = 168 MHz SYSCLK
  RCC_OscInitStruct.PLL.PLLQ = 7;             // 336 / 7 = 48 MHz USB OTG FS

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    // Fallback to 16 MHz internal HSI -> 168 MHz SYSCLK, 48 MHz USB
    s_hseClockOk = false;
    RCC_OscInitStruct = {};
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 16;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;
    HAL_RCC_OscConfig(&RCC_OscInitStruct);
  } else {
    s_hseClockOk = true;
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;  // 168 MHz
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;   // 42 MHz (TIM2..7 clock = 84 MHz)
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;   // 84 MHz (TIM1/8..11 clock = 168 MHz)
  HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5);
}

#else
  #error "Unsupported STM32 MCU family in hal_mcu.cpp"
#endif

// ============================================================================
// Pin Remap / USB Re-enumeration / Status LED
// ============================================================================
void halReleaseJtagPins() {
#if defined(STM32F1xx) && defined(BOARD_RELEASE_JTAG_PINS) && BOARD_RELEASE_JTAG_PINS
  // Frees PA15, PB3, PB4 while preserving SWD (PA13/PA14) for ST-Link debugging
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG();
#endif
}

void halUsbSoftReenum() {
#if BOARD_USB_SOFT_REENUM && defined(BOARD_USB_DP_PIN)
  // Pull USB D+ LOW briefly so host xHCI detects unplug/replug on STM32F103 reset
  pinMode(BOARD_USB_DP_PIN, OUTPUT);
  digitalWrite(BOARD_USB_DP_PIN, LOW);
  delay(250);
  pinMode(BOARD_USB_DP_PIN, INPUT);
#endif
}

void halStatusLedInit() {
  pinMode(STATUS_LED_PIN, OUTPUT);
  halStatusLedWrite(false);
}

void halStatusLedWrite(bool on) {
#if STATUS_LED_ACTIVE_HIGH
  digitalWrite(STATUS_LED_PIN, on ? HIGH : LOW);
#else
  digitalWrite(STATUS_LED_PIN, on ? LOW : HIGH);
#endif
}

// ============================================================================
// Independent Watchdog (IWDG) - LSI ~40 kHz (F1) / ~32 kHz (F4)
// ============================================================================
void halWatchdogInit(uint32_t timeoutMs) {
  if (timeoutMs == 0UL) return;

#if defined(STM32F4xx)
  const uint32_t lsiHz = 32000UL;
#else
  const uint32_t lsiHz = 40000UL;
#endif
  // Prescaler = /64 -> tick ~1.6 ms (F1) or 2.0 ms (F4); reload max 4095 -> ~6.5s..8.1s max
  uint32_t reload = (timeoutMs * (lsiHz / 64UL)) / 1000UL;
  if (reload < 10UL) reload = 10UL;
  if (reload > 4095UL) reload = 4095UL;

  IWDG->KR = 0x5555U;   // Enable write access to PR and RLR
  IWDG->PR = 0x04U;     // Prescaler /64
  IWDG->RLR = reload;
  IWDG->KR = 0xAAAAU;   // Reload counter
  IWDG->KR = 0xCCCCU;   // Start watchdog
}

void halWatchdogFeed() {
  IWDG->KR = 0xAAAAU;
}

// ============================================================================
// Internal Flash Persistence
// ============================================================================
bool halFlashRead(void *dst, size_t len) {
#if defined(CONFIG_FLASH_ADDR)
  if (!dst || len == 0) return false;
  memcpy(dst, reinterpret_cast<const void *>(CONFIG_FLASH_ADDR), len);
  return true;
#else
  (void)dst;
  (void)len;
  return false;
#endif
}

bool halFlashWrite(const void *src, size_t len) {
#if defined(HAL_FLASH_MODULE_ENABLED) && defined(CONFIG_FLASH_ADDR)
  if (!src || len == 0) return false;

  halWatchdogFeed();
  HAL_FLASH_Unlock();

  FLASH_EraseInitTypeDef eraseInit = {};
  uint32_t eraseError = 0;

#if defined(STM32F1xx)
  eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
  eraseInit.PageAddress = CONFIG_FLASH_ADDR;
  eraseInit.NbPages = (uint32_t)((len + CONFIG_FLASH_PAGE_SIZE - 1UL) / CONFIG_FLASH_PAGE_SIZE);
  if (eraseInit.NbPages == 0) eraseInit.NbPages = 1;
#elif defined(STM32F4xx)
  eraseInit.TypeErase = FLASH_TYPEERASE_SECTORS;
  eraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3; // 2.7V - 3.6V
  eraseInit.Sector = CONFIG_FLASH_SECTOR;
  eraseInit.NbSectors = 1;
#endif

  if (HAL_FLASHEx_Erase(&eraseInit, &eraseError) != HAL_OK) {
    HAL_FLASH_Lock();
    halWatchdogFeed();
    return false;
  }

  halWatchdogFeed();

  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(src);
  bool ok = true;

#if defined(STM32F1xx)
  for (size_t offset = 0; offset < len; offset += 2) {
    uint16_t hw = 0xFFFFU;
    hw = bytes[offset];
    if (offset + 1 < len) {
      hw |= (uint16_t)bytes[offset + 1] << 8;
    }
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, CONFIG_FLASH_ADDR + offset, hw) != HAL_OK) {
      ok = false;
      break;
    }
  }
#elif defined(STM32F4xx)
  for (size_t offset = 0; offset < len; offset += 4) {
    uint32_t word = 0xFFFFFFFFUL;
    size_t remain = len - offset;
    if (remain > 4) remain = 4;
    memcpy(&word, bytes + offset, remain);
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, CONFIG_FLASH_ADDR + offset, word) != HAL_OK) {
      ok = false;
      break;
    }
  }
#endif

  HAL_FLASH_Lock();
  halWatchdogFeed();
  return ok;
#else
  (void)src;
  (void)len;
  return false;
#endif
}
