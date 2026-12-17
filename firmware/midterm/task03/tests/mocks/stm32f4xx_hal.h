#ifndef MOCK_STM32F4XX_HAL_H
#define MOCK_STM32F4XX_HAL_H

#include <stdint.h>

typedef enum {
  HAL_OK = 0x00U,
  HAL_ERROR = 0x01U,
  HAL_BUSY = 0x02U,
  HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

typedef struct {
  int unused;
} TIM_HandleTypeDef;

typedef struct {
  int unused;
} UART_HandleTypeDef;

#define TIM_CHANNEL_1 0x00000000U
#define TIM_CHANNEL_2 0x00000004U

uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel);
void mock_hal_set_compare(TIM_HandleTypeDef *htim, uint32_t channel,
                          uint32_t compare);
uint32_t mock_hal_get_ccr(uint32_t channel);
int mock_hal_pwm_started(uint32_t channel);
void mock_hal_reset(void);

#define __HAL_TIM_SET_COMPARE(htim, channel, compare) \
  mock_hal_set_compare((htim), (channel), (compare))

#endif /* MOCK_STM32F4XX_HAL_H */
