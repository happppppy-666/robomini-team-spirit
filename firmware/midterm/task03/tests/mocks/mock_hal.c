#include "stm32f4xx_hal.h"

TIM_HandleTypeDef htim3;

static uint32_t s_ccr_ch1;
static uint32_t s_ccr_ch2;
static int s_started_ch1;
static int s_started_ch2;

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel) {
  if (htim != &htim3) {
    return HAL_ERROR;
  }
  if (channel == TIM_CHANNEL_1) {
    s_started_ch1 = 1;
  } else if (channel == TIM_CHANNEL_2) {
    s_started_ch2 = 1;
  }
  return HAL_OK;
}

void mock_hal_set_compare(TIM_HandleTypeDef *htim, uint32_t channel,
                          uint32_t compare) {
  (void)htim;
  if (channel == TIM_CHANNEL_1) {
    s_ccr_ch1 = compare;
  } else if (channel == TIM_CHANNEL_2) {
    s_ccr_ch2 = compare;
  }
}

uint32_t mock_hal_get_ccr(uint32_t channel) {
  return (channel == TIM_CHANNEL_1) ? s_ccr_ch1 : s_ccr_ch2;
}

int mock_hal_pwm_started(uint32_t channel) {
  return (channel == TIM_CHANNEL_1) ? s_started_ch1 : s_started_ch2;
}

void mock_hal_reset(void) {
  s_ccr_ch1 = 0U;
  s_ccr_ch2 = 0U;
  s_started_ch1 = 0;
  s_started_ch2 = 0;
}
