/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    motor.h
  * @brief   BTS7960(BT-2) + 32GP-31ZY 直流减速电机 闭环速度控制
  *
  * 硬件连接:
   *   TIM4_CH1 (PD12) -> BTS7960 LPWM   (反转 PWM)   ← 按实际接线
   *   TIM4_CH2 (PD13) -> BTS7960 RPWM   (正转 PWM)
  *   TIM2_CH1 (PA0)  -> 编码器 A 相
  *   TIM2_CH2 (PA1)  -> 编码器 B 相   (A/B 可互换)
  *   BTS7960 的 R_EN / L_EN 必须接高电平
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MOTOR_H__
#define __MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* ============================================================================
 * 可调参数（请按实际电机铭牌核对）
 * ==========================================================================*/

/** 编码器线数（电机轴每转的脉冲数，32GP-31ZY 常见为 11） */
#define MOTOR_ENCODER_PPR       11.0f

/** 减速比（电机轴转速 / 输出轴转速，32GP-31ZY 常见为 30） */
#define MOTOR_GEAR_RATIO        30.0f

/** 编码器计数方向：+1 = 正转时计数增加，-1 = 取反。上电自检会自动修正 */
#define MOTOR_ENCODER_DIR       (+1)

/** 4 倍频后输出轴每转一圈的计数值 */
#define MOTOR_COUNTS_PER_REV    (MOTOR_ENCODER_PPR * 4.0f * MOTOR_GEAR_RATIO)

/** 每个计数对应的输出轴转速 (rpm)，控制周期 10 ms 内的差值换算 */
#define MOTOR_RPM_PER_COUNT \
  ((60.0f * (float)MOTOR_CTRL_FREQ_HZ) / MOTOR_COUNTS_PER_REV)

/** 速度环控制频率，由 TIM6 中断驱动 */
#define MOTOR_CTRL_FREQ_HZ      100U

/** 速度环控制周期 (s) */
#define MOTOR_CTRL_DT_S         (1.0f / (float)MOTOR_CTRL_FREQ_HZ)

/** 目标转速限幅 (rpm) */
#define MOTOR_MAX_RPM           200.0f

/** 认为电机已停转的转速阈值 (rpm) */
#define MOTOR_STANDSTILL_RPM    1.5f

/** PWM 占空比满量程（千分比），1000 = 100% */
#define MOTOR_PWM_MAX           1000

/** 默认 PI 参数（单位: 千分比 / rpm） */
#define MOTOR_DEFAULT_KP        0.50f
#define MOTOR_DEFAULT_KI        6.00f

/** 上电方向自检：施加的占空比 / 持续时间 / 最小有效计数
 *  25%(250) 占空比在带减速箱电机上可能克服不了静摩擦，起不来就测不到编码器方向；
 *  实测 60% 起不来、100% 常高不开关也不起转，改用 80% 开关 PWM 点动 500 ms。 */
#define MOTOR_CALIB_DUTY        800
#define MOTOR_CALIB_TIME_MS     500U
#define MOTOR_CALIB_MIN_COUNTS  20

/* Exported functions prototypes ---------------------------------------------*/

/** 初始化：启动 PWM、编码器、控制定时器（需在 MX_xxx_Init 之后调用） */
void    Motor_Init(void);

/** 直接设置 PWM 占空比，范围 -MOTOR_PWM_MAX ~ +MOTOR_PWM_MAX（正数=RPWM/正转） */
void    Motor_SetPWM(int16_t duty);

/** 设置目标转速 (rpm)，正数正转、负数反转，自动限幅 */
void    Motor_SetTargetRpm(float rpm);

/** 使能/停止闭环控制（失能时输出 0 并清积分） */
void    Motor_Enable(uint8_t enable);

/** 急停：目标清零并失能 */
void    Motor_Stop(void);

/** 在线修改 PI 参数 */
void    Motor_SetGains(float kp, float ki);

/** 读取当前状态 */
float   Motor_GetTargetRpm(void);
float   Motor_GetActualRpm(void);
int16_t Motor_GetPwm(void);
uint8_t Motor_IsEnabled(void);
float   Motor_GetKp(void);
float   Motor_GetKi(void);
int8_t  Motor_GetDirectionSign(void);

/** 控制周期任务，由 TIM6 中断每 10 ms 调用一次 */
void    Motor_ControlUpdate(void);

/** 编码器方向自检：短时正转，根据计数符号自动确定方向。 */
void    Motor_CalibrateDirection(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H__ */
