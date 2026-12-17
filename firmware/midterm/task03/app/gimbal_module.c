#include "gimbal_module.h"
#include "gimbal_app.h"
#include "gimbal_config.h"
#include "servo.h"
#include "servo_platform.h"
#include "usart.h"
#include "app_config.h"

#include <stdio.h>

extern void Error_Handler(void);

/**
  * @brief  Terminal 回复：经 USART3 发给 ESP32-S3 转发到手机，同时打印到调试口。
  */
static void Gimbal_Reply(const char *text, uint16_t len)
{
  if ((text == NULL) || (len == 0U))
  {
    return;
  }
  (void)HAL_UART_Transmit(&huart3, (uint8_t *)text, len, 100U);
  printf("%s", text);
}

void Gimbal_Module_PrintHelp(void)
{
  printf(" BLE Terminal -> 云台: S,1,角度(偏航) / S,2,角度(俯仰) / S,0,90 回中\r\n");
  printf("       CENTER / STATUS / HELP\r\n");
  printf("       GIMBAL ON: 接管 Gamepad (有电机时先停电机) / GIMBAL OFF: 交还\r\n");
}

void Gimbal_Module_Init(void)
{
  /* TIM3 CH1/CH2 (PA6/PA7) 50 Hz + TIM7 10 ms，仅占用云台自己的定时器。 */
  Servo_Platform_Init();
  servo_init();
  Gimbal_Init(Gimbal_Reply);

#if !APP_ENABLE_MOTOR
  /* 单独调试云台时没有电机需要让出，上电即接受 Gamepad，仍可用 GIMBAL OFF 关闭。 */
  Gimbal_SetGamepadActive(1U);
#endif

  if (HAL_TIM_Base_Start_IT(&htim7) != HAL_OK)
  {
    Error_Handler();
  }

  printf("\r\n==============================================\r\n");
  printf(" [GIMBAL] MG995 双轴云台: YAW=PA6/PITCH=PA7\r\n");
  printf(" PWM=TIM3 50 Hz, 限速节拍=TIM7 10 ms, 软限位 %.0f~%.0f 度\r\n",
         (double)GIMBAL_YAW_MIN_DEG, (double)GIMBAL_YAW_MAX_DEG);
  Gimbal_Module_PrintHelp();
  printf("==============================================\r\n");
}

void Gimbal_Module_TimerTick(void)
{
  servo_task();
}

void Gimbal_Module_OnTerminalData(const uint8_t *data, uint8_t len)
{
  Gimbal_OnTerminalData(data, len);
}

void Gimbal_Module_HandleGamepad(const Dabble_GamePad_t *pad)
{
  gimbal_pad_t gp;

  if (pad == NULL)
  {
    return;
  }

  gp.mode = (pad->mode == DABBLE_MODE_ANALOG) ? GIMBAL_PAD_ANALOG : GIMBAL_PAD_DIGITAL;
  gp.buttons = pad->buttons;
  gp.angle = pad->angle;
  gp.radius = pad->radius;
  Gimbal_HandleGamepad(&gp);
}

uint8_t Gimbal_Module_GamepadActive(void)
{
  return Gimbal_GamepadActive();
}
