#include "servo_platform.h"

extern void Error_Handler(void);

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim7;

void Servo_Platform_Init(void) {
  GPIO_InitTypeDef gpio = {0};
  TIM_OC_InitTypeDef oc = {0};

  /* 云台两轴引脚：PA6 = TIM3_CH1 (YAW)，PA7 = TIM3_CH2 (PITCH)。 */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();

  gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOA, &gpio);

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83U;          /* 84 MHz / (83 + 1) = 1 MHz */
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999U;          /* 20000 us = 20 ms = 50 Hz */
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) {
    Error_Handler();
  }

  oc.OCMode = TIM_OCMODE_PWM1;
  oc.Pulse = 0U;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_2) != HAL_OK) {
    Error_Handler();
  }

  /* 云台限速节拍：TIM7 独立 10 ms，不再借用电机的 TIM6。 */
  __HAL_RCC_TIM7_CLK_ENABLE();
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 8400U - 1U;   /* 84 MHz / 8400 = 10 kHz */
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 100U - 1U;       /* 10 kHz / 100 = 100 Hz = 10 ms */
  htim7.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK) {
    Error_Handler();
  }

  /* 优先级低于电机 TIM6(2)，只做缓慢角度推进，不抢速度环。 */
  HAL_NVIC_SetPriority(TIM7_IRQn, 3U, 0U);
  HAL_NVIC_EnableIRQ(TIM7_IRQn);
}
