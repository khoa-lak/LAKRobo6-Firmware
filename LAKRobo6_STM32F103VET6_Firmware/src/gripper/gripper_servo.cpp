#include "gripper_servo.h"
#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "board_config.h"
#include "config_store/config_store.h"

static TIM_HandleTypeDef s_htim1 = {};
static bool s_timReady = false;
static bool s_pwmActive = false;
static float s_currentMm = DEFAULT_GRIPPER_MAX_MM;
static uint16_t s_targetPulseUs = DEFAULT_GRIPPER_OPEN_US;
static float s_livePulseUs = (float)DEFAULT_GRIPPER_OPEN_US;
static uint32_t s_lastSlewMs = 0;
static bool s_autoRelaxWhenSettled = false;
static uint32_t s_settledSinceMs = 0;
static uint32_t s_autoRelaxDelayMs = 420UL;

// Smooth slew rate: 3.5 us/ms (~285 ms for a 1000 us = 90 deg S3003 sweep).
// Eliminates 1.2A inrush current brownouts ("co luc ra het co luc khong") and 4-bar linkage jamming.
static const float SERVO_SLEW_US_PER_MS = 3.5f;

static uint32_t getTim1ClockHz() {
  uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
#if defined(STM32F1xx) || defined(STM32F4xx)
  if ((RCC->CFGR & RCC_CFGR_PPRE2) != RCC_CFGR_PPRE2_DIV1) {
    return pclk2 * 2UL;
  }
  return pclk2;
#else
  return pclk2;
#endif
}

static void configurePe12AfPwmPin() {
  __HAL_RCC_GPIOE_CLK_ENABLE();
  GPIO_InitTypeDef gpio = {};
  gpio.Pin = GPIO_PIN_12;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
#if defined(STM32F1xx)
  __HAL_RCC_AFIO_CLK_ENABLE();
  // Full remap TIM1 so TIM1_CH3N routes directly to PE12 (leaves PA11/PA12 USB untouched)
  __HAL_AFIO_REMAP_TIM1_ENABLE();
#elif defined(STM32F4xx)
  gpio.Pull = GPIO_NOPULL;
  gpio.Alternate = GPIO_AF1_TIM1;
#endif
  HAL_GPIO_Init(GPIOE, &gpio);
}

static void configurePe12LowGpio() {
  __HAL_RCC_GPIOE_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_12, GPIO_PIN_RESET);
  GPIO_InitTypeDef gpio = {};
  gpio.Pin = GPIO_PIN_12;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
#if defined(STM32F4xx)
  gpio.Pull = GPIO_NOPULL;
#endif
  HAL_GPIO_Init(GPIOE, &gpio);
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_12, GPIO_PIN_RESET);
}

// Monotone 3-point PCHIP interpolation through (r=0 -> y0), (r=0.5 -> y1), (r=1.0 -> y2)
static float interpMonotone3Pt(float r, float y0, float y1, float y2) {
  r = constrain(r, 0.0f, 1.0f);
  float d0 = 2.0f * (y1 - y0);
  float d1 = 2.0f * (y2 - y1);

  float m1 = 0.0f;
  if (d0 * d1 > 0.0f) {
    m1 = (2.0f * d0 * d1) / (d0 + d1);
  }
  float m0 = ((2.0f * d0 - m1) * d0 <= 0.0f) ? 0.0f : (2.0f * d0 - m1);
  if (fabsf(m0) > 3.0f * fabsf(d0)) m0 = 3.0f * d0;
  float m2 = ((2.0f * d1 - m1) * d1 <= 0.0f) ? 0.0f : (2.0f * d1 - m1);
  if (fabsf(m2) > 3.0f * fabsf(d1)) m2 = 3.0f * d1;

  float t, ya, yb, ma, mb;
  const float h = 0.5f;
  if (r <= 0.5f) {
    t = r / h;
    ya = y0; yb = y1; ma = m0; mb = m1;
  } else {
    t = (r - 0.5f) / h;
    ya = y1; yb = y2; ma = m1; mb = m2;
  }
  float t2 = t * t;
  float t3 = t2 * t;
  float h00 =  2.0f * t3 - 3.0f * t2 + 1.0f;
  float h10 =         t3 - 2.0f * t2 + t;
  float h01 = -2.0f * t3 + 3.0f * t2;
  float h11 =         t3 -        t2;
  return h00 * ya + h10 * h * ma + h01 * yb + h11 * h * mb;
}

static uint16_t mmToPulseUs(float widthMm) {
  float maxMm = (g_config.gripperMaxMm > 1.0f) ? g_config.gripperMaxMm : DEFAULT_GRIPPER_MAX_MM;
  float clampedMm = constrain(widthMm, 0.0f, maxMm);
  float r = clampedMm / maxMm; // 0.0 = closed (0mm), 1.0 = full open (maxMm)

  float closeUs = (float)constrain((int)g_config.gripperCloseUs, GRIPPER_MIN_PULSE_US, GRIPPER_MAX_PULSE_US);
  float openUs  = (float)constrain((int)g_config.gripperOpenUs,  GRIPPER_MIN_PULSE_US, GRIPPER_MAX_PULSE_US);
  uint8_t mode  = g_config.gripperLinkageMode;

  float usF = closeUs;
  if (mode == GRIP_MODE_3POINT_CAL &&
      g_config.gripperMidUs >= GRIPPER_MIN_PULSE_US &&
      g_config.gripperMidUs <= GRIPPER_MAX_PULSE_US) {
    float midUs = (float)g_config.gripperMidUs;
    usF = interpMonotone3Pt(r, closeUs, midUs, openUs);
  } else {
    float u = r;
    if (mode == GRIP_MODE_4BAR_ARCSIN) {
      // Exact inverse kinematics of 90-deg crank-slider linkage (W = Wmax * sin(phi))
      u = (2.0f / 3.14159265f) * asinf(constrain(r, 0.0f, 1.0f));
    } else if (mode == GRIP_MODE_4BAR_ARCCOS) {
      // Exact inverse kinematics of 90-deg crank-slider linkage (W = Wmax * (1 - cos(phi)))
      u = (2.0f / 3.14159265f) * acosf(constrain(1.0f - r, 0.0f, 1.0f));
    }
    usF = closeUs + u * (openUs - closeUs);
  }

  long us = lroundf(usF);
  return (uint16_t)constrain(us, (long)GRIPPER_MIN_PULSE_US, (long)GRIPPER_MAX_PULSE_US);
}

static void startOrUpdateTargetPulse(uint16_t targetUs, bool immediate, bool autoRelaxOnSettle, uint32_t relaxDelayMs = 420UL) {
  if (!s_timReady) return;
  s_targetPulseUs = targetUs;
  s_autoRelaxWhenSettled = autoRelaxOnSettle;
  s_autoRelaxDelayMs = relaxDelayMs;
  s_settledSinceMs = 0;
  if (!s_pwmActive) {
    // First engagement after boot or release: start directly at target pulse without jump from stale state
    s_livePulseUs = (float)targetUs;
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_3, targetUs);
    __HAL_TIM_SET_COUNTER(&s_htim1, 0);
    configurePe12AfPwmPin();
    HAL_TIMEx_PWMN_Start(&s_htim1, TIM_CHANNEL_3);
    s_pwmActive = true;
    s_lastSlewMs = millis();
  } else if (immediate) {
    s_livePulseUs = (float)targetUs;
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_3, targetUs);
    s_lastSlewMs = millis();
  }
}

void gripperInit() {
  __HAL_RCC_TIM1_CLK_ENABLE();
  configurePe12LowGpio();

  uint32_t timClk = getTim1ClockHz();
  uint32_t prescaler = (timClk >= 1000000UL) ? ((timClk / 1000000UL) - 1UL) : 71UL;

  s_htim1 = {};
  s_htim1.Instance = TIM1;
  s_htim1.Init.Prescaler = prescaler;                 // 1 MHz = 1.0 us resolution
  s_htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  s_htim1.Init.Period = 20000UL - 1UL;                // 20,000 us = 50.0 Hz (Futaba S3003 standard)
  s_htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  s_htim1.Init.RepetitionCounter = 0;
  s_htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

  if (HAL_TIM_PWM_Init(&s_htim1) != HAL_OK) {
    s_timReady = false;
    return;
  }

  TIM_BreakDeadTimeConfigTypeDef bdt = {};
  bdt.OffStateRunMode = TIM_OSSR_DISABLE;
  bdt.OffStateIDLEMode = TIM_OSSI_DISABLE;
  bdt.LockLevel = TIM_LOCKLEVEL_OFF;
  bdt.DeadTime = 0;
  bdt.BreakState = TIM_BREAK_DISABLE;
  bdt.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  bdt.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  HAL_TIMEx_ConfigBreakDeadTime(&s_htim1, &bdt);

  s_currentMm = (g_config.gripperMaxMm > 1.0f) ? g_config.gripperMaxMm : DEFAULT_GRIPPER_MAX_MM;
  s_targetPulseUs = mmToPulseUs(s_currentMm);
  s_livePulseUs = (float)s_targetPulseUs;

  TIM_OC_InitTypeDef oc = {};
  oc.OCMode = TIM_OCMODE_PWM1;
  oc.Pulse = s_targetPulseUs;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  oc.OCIdleState = TIM_OCIDLESTATE_RESET;
  oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;

  if (HAL_TIM_PWM_ConfigChannel(&s_htim1, &oc, TIM_CHANNEL_3) != HAL_OK) {
    s_timReady = false;
    return;
  }

  // CRITICAL: Enable CCR3 preload so pulse-width updates take effect cleanly on 20 ms frame rollover (never mid-pulse!)
  __HAL_TIM_ENABLE_OCxPRELOAD(&s_htim1, TIM_CHANNEL_3);
  SET_BIT(TIM1->CR1, TIM_CR1_ARPE);

  s_timReady = true;
  s_pwmActive = false;
  s_lastSlewMs = millis();
}

void gripperUpdate() {
  if (!s_timReady || !s_pwmActive) return;
  uint32_t now = millis();
  uint32_t dt = now - s_lastSlewMs;
  if (dt == 0) return;
  s_lastSlewMs = now;

  float tgt = (float)s_targetPulseUs;
  float diff = tgt - s_livePulseUs;
  if (fabsf(diff) <= 0.5f) {
    if ((uint16_t)lroundf(s_livePulseUs) != s_targetPulseUs) {
      s_livePulseUs = tgt;
      __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_3, s_targetPulseUs);
    }
    if (s_autoRelaxWhenSettled) {
      if (s_settledSinceMs == 0) {
        s_settledSinceMs = now;
      } else if ((now - s_settledSinceMs) >= s_autoRelaxDelayMs) {
        // Reached Open position and settled -> cut PWM on PE12 to eliminate analog S3003 endstop hunting/twitching!
        s_autoRelaxWhenSettled = false;
        s_settledSinceMs = 0;
        gripperRelease();
      }
    }
    return;
  }
  s_settledSinceMs = 0;

  float maxStep = SERVO_SLEW_US_PER_MS * (float)min(dt, 25UL);
  if (fabsf(diff) <= maxStep) {
    s_livePulseUs = tgt;
  } else {
    s_livePulseUs += (diff > 0.0f) ? maxStep : -maxStep;
  }
  uint16_t nextUs = (uint16_t)constrain(lroundf(s_livePulseUs), (long)GRIPPER_MIN_PULSE_US, (long)GRIPPER_MAX_PULSE_US);
  __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_3, nextUs);
}

void gripperSetMm(float widthMm) {
  float maxMm = (g_config.gripperMaxMm > 1.0f) ? g_config.gripperMaxMm : DEFAULT_GRIPPER_MAX_MM;
  s_currentMm = constrain(widthMm, 0.0f, maxMm);
  uint16_t targetUs = mmToPulseUs(s_currentMm);
  // Auto-relax 420ms AFTER opening wide (>= 95% maxMm, no object gripped) to prevent S3003 endpoint twitching;
  // keep full holding PWM active whenever closed or gripping a part (< 95% maxMm)!
  bool isFullOpen = (s_currentMm >= (maxMm - 1.5f));
  startOrUpdateTargetPulse(targetUs, false, isFullOpen, 420UL);
}

void gripperSetPulseUs(uint16_t pulseUs, bool immediate) {
  uint16_t clamped = (uint16_t)constrain((int)pulseUs, GRIPPER_MIN_PULSE_US, GRIPPER_MAX_PULSE_US);
  float closeUs = (float)g_config.gripperCloseUs;
  float openUs  = (float)g_config.gripperOpenUs;
  float maxMm   = (g_config.gripperMaxMm > 1.0f) ? g_config.gripperMaxMm : DEFAULT_GRIPPER_MAX_MM;
  if (fabsf(openUs - closeUs) > 1.0f) {
    float u = constrain(((float)clamped - closeUs) / (openUs - closeUs), 0.0f, 1.0f);
    if (g_config.gripperLinkageMode == GRIP_MODE_4BAR_ARCSIN) {
      s_currentMm = maxMm * sinf(0.5f * 3.14159265f * u);
    } else if (g_config.gripperLinkageMode == GRIP_MODE_4BAR_ARCCOS) {
      s_currentMm = maxMm * (1.0f - cosf(0.5f * 3.14159265f * u));
    } else {
      s_currentMm = u * maxMm;
    }
  }
  // Auto-relax after 1.2s during raw probe testing so servo never overheats if pushed into a hard stop
  startOrUpdateTargetPulse(clamped, immediate, true, 1200UL);
}

void gripperRelease() {
  if (s_timReady && s_pwmActive) {
    HAL_TIMEx_PWMN_Stop(&s_htim1, TIM_CHANNEL_3);
  }
  s_pwmActive = false;
  configurePe12LowGpio();
}

void gripperApplyConfig() {
  float maxMm = (g_config.gripperMaxMm > 1.0f) ? g_config.gripperMaxMm : DEFAULT_GRIPPER_MAX_MM;
  if (s_currentMm > maxMm) s_currentMm = maxMm;
  uint16_t targetUs = mmToPulseUs(s_currentMm);
  if (s_pwmActive && s_timReady) {
    bool isFullOpen = (s_currentMm >= (maxMm - 1.5f));
    startOrUpdateTargetPulse(targetUs, false, isFullOpen, 420UL);
  } else {
    s_targetPulseUs = targetUs;
    s_livePulseUs = (float)targetUs;
  }
}

float gripperGetCurrentMm() {
  return s_currentMm;
}

uint16_t gripperGetCurrentPulseUs() {
  return (uint16_t)lroundf(s_livePulseUs);
}

uint16_t gripperGetTargetPulseUs() {
  return s_targetPulseUs;
}

bool gripperIsActive() {
  return s_pwmActive;
}
