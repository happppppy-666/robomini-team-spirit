#ifndef SERVO_PLATFORM_H
#define SERVO_PLATFORM_H

#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 云台独立硬件资源：
 *   TIM3: PA6 -> TIM3_CH1 (YAW), PA7 -> TIM3_CH2 (PITCH)，50 Hz 舵机 PWM；
 *   TIM7: 10 ms 周期中断，只驱动 servo_task() 限速。
 * 不占用电机的 TIM2/TIM4/TIM6。
 * Servo_Platform_Init() 只配置资源；Gimbal_Module_Init() 负责启动。
 */
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim7;

void Servo_Platform_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_PLATFORM_H */
