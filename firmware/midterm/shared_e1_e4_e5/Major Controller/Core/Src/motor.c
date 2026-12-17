/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    motor.c
  * @brief   BTS7960(BT-2) + 32GP-31ZY 直流减速电机 闭环速度控制
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include "tim.h"

/* Private define ------------------------------------------------------------*/
#define ABS_F(x)           (((x) < 0.0f) ? -(x) : (x))
#define CLAMP_F(x, lo, hi) \
  do { if ((x) > (hi)) (x) = (hi); else if ((x) < (lo)) (x) = (lo); } while (0)

/* Private variables ---------------------------------------------------------*/
static int8_t   s_dir_sign   = MOTOR_ENCODER_DIR;  /* 编码器计数正方向 */
static float    s_target_rpm = 0.0f;               /* 目标转速 (rpm) */
static float    s_actual_rpm = 0.0f;               /* 实测转速 (rpm) */
static int16_t  s_pwm_duty   = 0;                  /* 当前占空比 (千分比) */
static float    s_kp         = MOTOR_DEFAULT_KP;   /* 比例系数 */
static float    s_ki         = MOTOR_DEFAULT_KI;   /* 积分系数 */
static float    s_integral   = 0.0f;               /* 积分项 */
static uint8_t  s_enabled    = 0U;                 /* 闭环使能标志 */
static uint8_t  s_calibrating = 0U;                /* 方向自检进行中标志 */
static uint32_t s_enc_last   = 0U;                 /* 上一次编码器计数 */

/* Private function prototypes -----------------------------------------------*/
static uint32_t Encoder_ReadDelta(void);

/* ==========================================================================*/
/*                              电机 PWM 输出                               */
/* ==========================================================================*/
/**
  * @brief  设置 BTS7960 的 PWM 占空比。
  * @param  duty 千分比: -1000(全速反转) ~ 0(停) ~ +1000(全速正转)
   * @note   实际接线: PD13/TIM4_CH2 -> RPWM，PD12/TIM4_CH1 -> LPWM。
   *         正数 -> PD13(RPWM) 输出、PD12(LPWM) 置 0；
   *         负数 -> PD12(LPWM) 输出、PD13(RPWM) 置 0。
  */
void Motor_SetPWM(int16_t duty)
{
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim4) + 1U;
  uint32_t compare;
  uint32_t magnitude;

  if (duty > (int16_t)MOTOR_PWM_MAX)
  {
    duty = (int16_t)MOTOR_PWM_MAX;
  }
  else if (duty < -(int16_t)MOTOR_PWM_MAX)
  {
    duty = -(int16_t)MOTOR_PWM_MAX;
  }

  magnitude = (duty >= 0) ? (uint32_t)duty : (uint32_t)(-duty);
  compare   = (magnitude * period) / (uint32_t)MOTOR_PWM_MAX;
  if ((compare >= period) && (magnitude > 0U))
  {
    compare = period;   /* 100% 占空比: CCR = ARR + 1 才能一直保持高电平 */
  }

  if (duty > 0)
  {
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0U);        /* PD12/LPWM */
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, compare);   /* PD13/RPWM */
  }
  else if (duty < 0)
  {
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0U);        /* PD13/RPWM */
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, compare);   /* PD12/LPWM */
  }
  else
  {
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0U);
  }

  s_pwm_duty = duty;
}

/* ==========================================================================*/
/*                              编码器测速                                  */
/* ==========================================================================*/
/**
  * @brief  读取 TIM2 计数增量（32 位无符号相减，天然处理溢出/回绕）。
  * @retval 本周期内的计数增量（按位解释即为带符号值）
  */
static uint32_t Encoder_ReadDelta(void)
{
  uint32_t now   = __HAL_TIM_GET_COUNTER(&htim2);
  uint32_t delta = now - s_enc_last;

  s_enc_last = now;
  return delta;
}

/* ==========================================================================*/
/*                              初始化                                      */
/* ==========================================================================*/
/**
  * @brief  启动 PWM / 编码器 / 控制定时器。
  * @note   必须在 MX_TIM2_Init()、MX_TIM4_Init()、MX_TIM6_Init() 之后调用。
  */
void Motor_Init(void)
{
  /* PWM: 两路都启动，占空比先清零，保证电机不会意外转动 */
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
  Motor_SetPWM(0);

  /* 编码器接口启动，并记录初始计数 */
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  s_enc_last = __HAL_TIM_GET_COUNTER(&htim2);

  /* 10 ms 速度环定时中断 */
  HAL_TIM_Base_Start_IT(&htim6);
}

/**
  * @brief  编码器方向自检。
  * @note   给定一段正向 PWM，观察计数符号：为负则说明 A/B 相或电机线接反，
  *         自动把编码器方向取反，使用户无需关心 A/B 相先后顺序。
  *         该函数阻塞约 0.5 s，仅在上电时调用一次。
  */
void Motor_CalibrateDirection(void)
{
  int32_t  total;
  uint32_t raw_start;
  uint32_t raw_end;

  s_calibrating = 1U;
  s_enabled = 0U;
  Motor_SetPWM(0);
  HAL_Delay(50);
  raw_start = __HAL_TIM_GET_COUNTER(&htim2); /* 用局部起点，不能被 TIM6 中断里更新的 s_enc_last 干扰 */
  s_enc_last = raw_start;

  Motor_SetPWM(MOTOR_CALIB_DUTY);          /* 开环正转 */
  HAL_Delay(MOTOR_CALIB_TIME_MS);
  raw_end = __HAL_TIM_GET_COUNTER(&htim2); /* 先取计数再刹车，避免刹车计数干扰 */

  Motor_SetPWM(0);
  total = (int32_t)(raw_end - raw_start);  /* 整段 300 ms 的总计数，而不是最后一个 10 ms 片段 */

  HAL_Delay(150);                          /* 等电机停稳 */
  s_enc_last = __HAL_TIM_GET_COUNTER(&htim2);

  if (total > (int32_t)MOTOR_CALIB_MIN_COUNTS)
  {
    s_dir_sign = 1;
  }
  else if (total < -(int32_t)MOTOR_CALIB_MIN_COUNTS)
  {
    s_dir_sign = -1;
  }
  else
  {
    /* 计数太少，编码器可能没接好，保持默认方向 */
  }

  s_calibrating = 0U;
}

/* ==========================================================================*/
/*                              闭环控制                                    */
/* ==========================================================================*/
/**
  * @brief  速度环计算，TIM6 中断每 10 ms 调用一次。
  */
void Motor_ControlUpdate(void)
{
  uint32_t delta;
  float    error;
  float    output;

  delta = Encoder_ReadDelta();
  s_actual_rpm = (float)(int32_t)delta * MOTOR_RPM_PER_COUNT * (float)s_dir_sign;

  /* 方向自检期间由自检函数直接给占空比，速度环让位 */
  if (s_calibrating != 0U)
  {
    return;
  }

  if (s_enabled == 0U)
  {
    s_integral = 0.0f;
    Motor_SetPWM(0);
    return;
  }

  error = s_target_rpm - s_actual_rpm;

  /* 积分累加 + 积分限幅（抗积分饱和） */
  s_integral += s_ki * error * MOTOR_CTRL_DT_S;
  CLAMP_F(s_integral, -(float)MOTOR_PWM_MAX, (float)MOTOR_PWM_MAX);

  output = s_kp * error + s_integral;
  CLAMP_F(output, -(float)MOTOR_PWM_MAX, (float)MOTOR_PWM_MAX);

  /* 目标为 0 且已基本停转: 清积分，避免残余占空比让电机嗡嗡抖动 */
  if ((s_target_rpm == 0.0f) && (ABS_F(s_actual_rpm) < MOTOR_STANDSTILL_RPM))
  {
    s_integral = 0.0f;
    output = 0.0f;
  }

  Motor_SetPWM((int16_t)output);
}

/* ==========================================================================*/
/*                              对外接口                                    */
/* ==========================================================================*/
void Motor_SetTargetRpm(float rpm)
{
  if (rpm > MOTOR_MAX_RPM)
  {
    rpm = MOTOR_MAX_RPM;
  }
  else if (rpm < -MOTOR_MAX_RPM)
  {
    rpm = -MOTOR_MAX_RPM;
  }
  s_target_rpm = rpm;
}

void Motor_Enable(uint8_t enable)
{
  if (enable != 0U)
  {
    s_enabled = 1U;
  }
  else
  {
    s_enabled = 0U;
    s_integral = 0.0f;
    Motor_SetPWM(0);
  }
}

void Motor_Stop(void)
{
  s_target_rpm = 0.0f;
  s_integral = 0.0f;
  s_enabled = 0U;
  Motor_SetPWM(0);
}

void Motor_SetGains(float kp, float ki)
{
  if (kp >= 0.0f)
  {
    s_kp = kp;
  }
  if (ki >= 0.0f)
  {
    s_ki = ki;
  }
}

float Motor_GetTargetRpm(void)
{
  return s_target_rpm;
}

float Motor_GetActualRpm(void)
{
  return s_actual_rpm;
}

int16_t Motor_GetPwm(void)
{
  return s_pwm_duty;
}

uint8_t Motor_IsEnabled(void)
{
  return s_enabled;
}

float Motor_GetKp(void)
{
  return s_kp;
}

float Motor_GetKi(void)
{
  return s_ki;
}

int8_t Motor_GetDirectionSign(void)
{
  return s_dir_sign;
}

/* ==========================================================================*/
/*                       HAL 回调：定时器周期中断                            */
/* ==========================================================================*/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    Motor_ControlUpdate();
  }
}
