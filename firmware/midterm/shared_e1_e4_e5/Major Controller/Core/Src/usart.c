/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   USART1 调试串口 (PA9 = TX, PA10 = RX, 115200-8-N-1)
  *          USART3 ESP32-S3 透传 (PB10 = TX, PB11 = RX, 115200-8-N-1)
  *          接收采用中断 + 环形缓冲；发送使用阻塞方式并重定向 printf
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "usart.h"

/* USER CODE BEGIN 0 */
#include <stdio.h>

/* USART1 接收环形缓冲区 */
static uint8_t           s_uart1_rx_byte;
static volatile uint8_t  s_uart1_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t s_uart1_rx_head = 0U;
static volatile uint16_t s_uart1_rx_tail = 0U;

/* USART3 接收环形缓冲区 */
static uint8_t           s_uart3_rx_byte;
static volatile uint8_t  s_uart3_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t s_uart3_rx_head = 0U;
static volatile uint16_t s_uart3_rx_tail = 0U;

/* USER CODE END 0 */

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;

/* USART1 init function */
void MX_USART1_UART_Init(void)
{
  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */
}

/* USART3 init function */
void MX_USART3_UART_Init(void)
{
  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */
}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10    ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART1 interrupt Init */
    HAL_NVIC_SetPriority(USART1_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  }
  else if(uartHandle->Instance==USART3)
  {
  /* USER CODE BEGIN USART3_MspInit 0 */

  /* USER CODE END USART3_MspInit 0 */
    /* USART3 clock enable */
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /**USART3 GPIO Configuration
    PB10     ------> USART3_TX
    PB11     ------> USART3_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* USART3 interrupt Init */
    HAL_NVIC_SetPriority(USART3_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
  /* USER CODE BEGIN USART3_MspInit 1 */

  /* USER CODE END USART3_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10    ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9|GPIO_PIN_10);

    /* USART1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART3)
  {
  /* USER CODE BEGIN USART3_MspDeInit 0 */

  /* USER CODE END USART3_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART3_CLK_DISABLE();

    /**USART3 GPIO Configuration
    PB10     ------> USART3_TX
    PB11     ------> USART3_RX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_10|GPIO_PIN_11);

    /* USART3 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART3_IRQn);
  /* USER CODE BEGIN USART3_MspDeInit 1 */

  /* USER CODE END USART3_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* ==========================================================================*/
/*                       USART1 环形缓冲接口                              */
/* ==========================================================================*/
void Uart_StartRx(void)
{
  s_uart1_rx_head = 0U;
  s_uart1_rx_tail = 0U;
  (void)HAL_UART_Receive_IT(&huart1, &s_uart1_rx_byte, 1U);
}

uint16_t Uart_Available(void)
{
  return (uint16_t)((s_uart1_rx_head + UART_RX_RING_SIZE - s_uart1_rx_tail) % UART_RX_RING_SIZE);
}

uint8_t Uart_ReadByte(uint8_t *byte)
{
  if ((byte == NULL) || (s_uart1_rx_tail == s_uart1_rx_head))
  {
    return 0U;
  }
  *byte = s_uart1_rx_ring[s_uart1_rx_tail];
  s_uart1_rx_tail = (uint16_t)((s_uart1_rx_tail + 1U) % UART_RX_RING_SIZE);
  return 1U;
}

/* ==========================================================================*/
/*                       USART3 环形缓冲接口                              */
/* ==========================================================================*/
void Ble_StartRx(void)
{
  s_uart3_rx_head = 0U;
  s_uart3_rx_tail = 0U;
  (void)HAL_UART_Receive_IT(&huart3, &s_uart3_rx_byte, 1U);
}

uint8_t Ble_ReadByte(uint8_t *byte)
{
  if ((byte == NULL) || (s_uart3_rx_tail == s_uart3_rx_head))
  {
    return 0U;
  }
  *byte = s_uart3_rx_ring[s_uart3_rx_tail];
  s_uart3_rx_tail = (uint16_t)((s_uart3_rx_tail + 1U) % UART_RX_RING_SIZE);
  return 1U;
}

/* ==========================================================================*/
/*                              printf 重定向                                */
/* ==========================================================================*/
#if defined(__GNUC__)
/* GCC (arm-none-eabi) / newlib */
int _write(int fd, char *ptr, int len)
{
  (void)fd;
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)ptr, (uint16_t)len, HAL_MAX_DELAY);
  return len;
}
#else
/* Keil MDK (ARMCC / ARMCLANG)，工程需勾选 Use MicroLIB */
int fputc(int ch, FILE *f)
{
  uint8_t c = (uint8_t)ch;
  (void)f;
  (void)HAL_UART_Transmit(&huart1, &c, 1U, HAL_MAX_DELAY);
  return ch;
}
#endif

/**
  * @brief  UART 接收完成回调：把收到的字节放入环形缓冲，并重新开启接收。
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uint16_t next = (uint16_t)((s_uart1_rx_head + 1U) % UART_RX_RING_SIZE);
    if (next != s_uart1_rx_tail)
    {
      s_uart1_rx_ring[s_uart1_rx_head] = s_uart1_rx_byte;
      s_uart1_rx_head = next;
    }
    (void)HAL_UART_Receive_IT(&huart1, &s_uart1_rx_byte, 1U);
  }
  else if (huart->Instance == USART3)
  {
    uint16_t next = (uint16_t)((s_uart3_rx_head + 1U) % UART_RX_RING_SIZE);
    if (next != s_uart3_rx_tail)
    {
      s_uart3_rx_ring[s_uart3_rx_head] = s_uart3_rx_byte;
      s_uart3_rx_head = next;
    }
    (void)HAL_UART_Receive_IT(&huart3, &s_uart3_rx_byte, 1U);
  }
}

/**
  * @brief  UART 错误回调：清除错误标志后重新开启接收，避免串口“卡死”。
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    s_uart1_rx_tail = s_uart1_rx_head;
    (void)HAL_UART_Receive_IT(&huart1, &s_uart1_rx_byte, 1U);
  }
  else if (huart->Instance == USART3)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    s_uart3_rx_tail = s_uart3_rx_head;
    (void)HAL_UART_Receive_IT(&huart3, &s_uart3_rx_byte, 1U);
  }
}

/* USER CODE END 1 */
