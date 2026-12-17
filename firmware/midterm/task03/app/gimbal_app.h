#ifndef GIMBAL_APP_H
#define GIMBAL_APP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 云台纯应用层：解析 Terminal 文本、把 Gamepad 映射为角度。
 * 不依赖 HAL、USART 或电机模块，可在 PC 上独立单元测试；
 * 平台相关代码集中在同目录的 gimbal_module.c / servo_platform.c。
 */

/* 与现有 Major Controller/Core/Inc/dabble.h 的 Dabble_GamePad_t 布局兼容。 */
#define GIMBAL_PAD_DIGITAL          0U
#define GIMBAL_PAD_ANALOG           1U

#define GIMBAL_BTN_START            (1U << 0)
#define GIMBAL_BTN_CROSS            (1U << 4)
#define GIMBAL_BTN_UP               (1U << 8)
#define GIMBAL_BTN_DOWN             (1U << 9)
#define GIMBAL_BTN_LEFT             (1U << 10)
#define GIMBAL_BTN_RIGHT            (1U << 11)

typedef struct {
  uint8_t  mode;      /* 0=数字按键, 1=模拟摇杆 */
  uint16_t buttons;   /* 数字模式: (方向字节<<8)|功能键字节 */
  uint16_t angle;     /* 模拟摇杆角度，0~345(或更大)，单位度 */
  uint8_t  radius;    /* 模拟摇杆半径 0~7 */
} gimbal_pad_t;

/* 回复文本的发送函数，由平台适配层注入（例如写 USART3 + USART1 调试口）。 */
typedef void (*gimbal_reply_fn)(const char *text, uint16_t len);

void Gimbal_Init(gimbal_reply_fn reply);

/*
 * 把一帧 Dabble Terminal 的文本数据喂给应用层。
 * 一帧可以包含若干以 CR/LF 分隔的命令；帧尾没有换行也会执行当前行。
 */
void Gimbal_OnTerminalData(const uint8_t *data, uint8_t len);

/* 1 表示 Gamepad 当前由云台接管；0 表示仍归电机原有逻辑。 */
uint8_t Gimbal_GamepadActive(void);

/*
 * 设置 Gamepad 是否归云台。
 * 双模块固件由 Terminal 的 GIMBAL ON/OFF 控制；
 * 仅云台调试固件在初始化时直接设为 1，无需借用电机模式。
 */
void Gimbal_SetGamepadActive(uint8_t active);

/*
 * 仅在 Gimbal_GamepadActive()==1 时由主循环调用。
 * 模拟摇杆按绝对位置映射云台角度；松杆回中会回 90°/90°。
 * 数字键：上/下/左/右每次步进，START 或 CROSS 回中。
 */
void Gimbal_HandleGamepad(const gimbal_pad_t *pad);

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_APP_H */
