/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    dabble.h
  * @brief   Dabble 库 GamePad 模块解析（从 USART3 / ESP32-S3 蓝牙透传读取）
  *
  * 协议依据：STEMpedia DabbleESP32 官方库（DabbleESP32.cpp / GamePadModule.cpp）
  *
  * 帧格式： 0xFF | ModuleID | FuncID | ArgCount | ArgLen0 | Data0... | ... | 0x00
  *   没有 0x55、没有校验和，帧尾只有 1 个 0x00；
  *   ArgCount 为参数个数，每个参数前有 1 字节长度。
  *
  *   GamePad Module ID = 0x01
  *   Function ID:
  *     0x01 = 数字模式：1 个参数，长度 2
  *            arg[0] = 功能键位图（START/SELECT/TRIANGLE/CIRCLE/CROSS/SQUARE）
  *            arg[1] = 方向键位图（UP/DOWN/LEFT/RIGHT）
  *     0x02 = 模拟摇杆：1 个参数，长度 2
  *            arg[0] = 功能键位图（同上）
  *            arg[1]: angle = (arg[1] >> 3) * 15°，radius = arg[1] & 0x07
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __DABBLE_H__
#define __DABBLE_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported defines ----------------------------------------------------------*/
/* GamePad arg[0] 功能键位（官方 GamePadModule.h） */
#define DABBLE_BTN_START        (1U << 0)
#define DABBLE_BTN_SELECT       (1U << 1)
#define DABBLE_BTN_TRIANGLE     (1U << 2)
#define DABBLE_BTN_CIRCLE       (1U << 3)
#define DABBLE_BTN_CROSS        (1U << 4)
#define DABBLE_BTN_SQUARE       (1U << 5)
/* GamePad arg[1] 数字模式方向键位（位于组合按钮位图的高字节） */
#define DABBLE_BTN_UP           (1U << 8)
#define DABBLE_BTN_DOWN         (1U << 9)
#define DABBLE_BTN_LEFT         (1U << 10)
#define DABBLE_BTN_RIGHT        (1U << 11)

/* GamePad 模式 */
#define DABBLE_MODE_DIGITAL     0U
#define DABBLE_MODE_ANALOG      1U

/* GamePad 模块 ID 与功能 ID */
#define DABBLE_MODULE_GAMEPAD   0x01U
#define DABBLE_FUNC_DIGITAL     0x01U
#define DABBLE_FUNC_ANALOG      0x02U
#define DABBLE_FUNC_ACCEL       0x03U

/* Exported types ------------------------------------------------------------*/
typedef struct {
    uint16_t buttons;   /* 数字模式: (arg[1] << 8) | arg[0]；模拟模式: 仅 arg[0] */
    uint16_t angle;     /* 模拟摇杆角度 0~345（步进 15°） */
    uint8_t  radius;    /* 模拟摇杆半径 0~7 */
    uint8_t  mode;      /* DABBLE_MODE_DIGITAL / DABBLE_MODE_ANALOG */
} Dabble_GamePad_t;

/* Exported functions prototypes ---------------------------------------------*/
/** 初始化 Dabble 解析器 */
void Dabble_Init(void);

/** 在主循环中调用，从 USART3 读取并解析 Dabble 帧 */
void Dabble_Process(void);

/** 获取 GamePad 最新状态 */
void Dabble_GetGamePad(Dabble_GamePad_t *pad);

#ifdef __cplusplus
}
#endif

#endif /* __DABBLE_H__ */
