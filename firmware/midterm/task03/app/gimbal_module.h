#ifndef GIMBAL_MODULE_H
#define GIMBAL_MODULE_H

#include <stdint.h>
#include "dabble.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 云台模块对外边界：
 *   - 自己管理 TIM3 的 50 Hz 舵机 PWM 与 TIM7 的 10 ms 限速节拍；
 *   - 接收 Dabble Terminal 文本与（接管后的）Gamepad 状态；
 *   - 不引用电机变量，也不停止电机。Gamepad 归属由 main.c 协调。
 */

void Gimbal_Module_Init(void);

/* 由 TIM7 周期中断调用。 */
void Gimbal_Module_TimerTick(void);

/* 注册为 Dabble Terminal 文本回调。 */
void Gimbal_Module_OnTerminalData(const uint8_t *data, uint8_t len);

/* 仅在 main.c 把 Gamepad 交给云台时调用。 */
void Gimbal_Module_HandleGamepad(const Dabble_GamePad_t *pad);

/* 1 表示云台当前接受 Gamepad（由 GIMBAL ON/OFF 或单云台调试模式决定）。 */
uint8_t Gimbal_Module_GamepadActive(void);

void Gimbal_Module_PrintHelp(void);

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_MODULE_H */
