/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.h
  * @brief   USART1 调试串口       (PA9  = TX, PA10 = RX, 115200-8-N-1)
  *          USART3 ESP32-S3 透传  (PB10 = TX, PB11 = RX, 115200-8-N-1)
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>

/* USER CODE END Includes */

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart3;

/* USER CODE BEGIN Private defines */
#define UART_RX_RING_SIZE   256U
/* USER CODE END Private defines */

void     MX_USART1_UART_Init(void);
void     MX_USART3_UART_Init(void);

/* ---------------- USART1：调试串口 ---------------- */
/** 启动 USART1 中断接收（初始化后必须调用一次） */
void     Uart_StartRx(void);

/** USART1 环形缓冲区中还有多少字节可读 */
uint16_t Uart_Available(void);

/** 读取 USART1 一个字节，成功返回 1，无数据返回 0 */
uint8_t  Uart_ReadByte(uint8_t *byte);

/* ---------------- USART3：ESP32-S3 蓝牙透传 ---------------- */
/** 启动 USART3 中断接收（初始化后必须调用一次） */
void     Ble_StartRx(void);

/** 读取 USART3 一个字节，成功返回 1，无数据返回 0 */
uint8_t  Ble_ReadByte(uint8_t *byte);

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */
