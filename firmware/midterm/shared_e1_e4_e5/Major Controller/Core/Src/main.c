/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "motor.h"
#include "usart.h"
#include "dabble.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CMD_LINE_MAX        32U     /* 单条串口命令最大长度 */
#define REPORT_PERIOD_MS    100U    /* 状态打印周期 */
#define BLE_RPM_STEP        20.0f   /* 数字模式上/下键每次调速步进 (rpm) */
#define BLE_RPM_PER_RADIUS  20.0f   /* 模拟摇杆每格半径对应转速 (rpm) */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static char     s_cmd_line[CMD_LINE_MAX];   /* 串口命令行缓冲 */
static uint16_t s_cmd_len = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static float    ParseFloat(const char *s, uint8_t *ok);
static void     ProcessCommand(char *cmd);
static void     PollCommands(void);
static void     PrintHelp(void);
static void     HandleBleGamePad(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_TIM6_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  /* 启动调试串口接收 */
  Uart_StartRx();

  /* 启动 ESP32-S3 蓝牙透传串口接收 + Dabble 解析器 */
  Ble_StartRx();
  Dabble_Init();

  /* 启动 PWM / 编码器 / 10 ms 速度环定时器 */
  Motor_Init();

  /* 编码器方向自检（A/B 相无需区分先后，约 0.5 s） */
  Motor_CalibrateDirection();

  printf("\r\n==============================================\r\n");
  printf(" BT-2(BTS7960) + 32GP-31ZY 电机速度控制\r\n");
  printf(" SYSCLK = %lu Hz\r\n", (unsigned long)HAL_RCC_GetSysClockFreq());
  printf(" 编码器: %d 线, 减速比 1:%d, 编码器方向 %+d\r\n",
         (int)MOTOR_ENCODER_PPR, (int)MOTOR_GEAR_RATIO, (int)Motor_GetDirectionSign());
  printf(" PI 参数: Kp=%.2f Ki=%.2f\r\n", Motor_GetKp(), Motor_GetKi());
  printf(" BLE: ESP32-S3 USART3 PB10/PB11 115200 (Dabble GamePad)\r\n");
  PrintHelp();
  printf("==============================================\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t last_report = HAL_GetTick();

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* 处理串口命令 */
    PollCommands();

    /* 解析蓝牙 Dabble GamePad 帧并执行控制 */
    Dabble_Process();
    HandleBleGamePad();

    /* 每 100 ms 上报一次运行状态 (VOFA+ FireWater 格式) */
    if ((HAL_GetTick() - last_report) >= REPORT_PERIOD_MS)
    {
      last_report = HAL_GetTick();
      printf("T:%.1f,A:%.1f,PWM:%d\r\n",
             Motor_GetTargetRpm(), Motor_GetActualRpm(), (int)Motor_GetPwm());
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;      /* 实测板上为 8 MHz 晶振: 8/8*336/2 = 168 MHz；配 25 会使主频仅 53.76 MHz */

  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/**
  * @brief  简易浮点解析（不依赖 strtof / sscanf，MicroLIB 下也安全）。
  * @param  s  字符串，允许前导正负号与小数点
  * @param  ok 解析成功置 1，失败置 0
  * @retval 解析结果
  */
static float ParseFloat(const char *s, uint8_t *ok)
{
  float   value  = 0.0f;
  float   scale  = 1.0f;
  int8_t  sign   = 1;
  uint8_t digits = 0U;

  *ok = 0U;
  if (s == NULL)
  {
    return 0.0f;
  }

  while ((*s == ' ') || (*s == '\t'))
  {
    s++;
  }
  if (*s == '+')
  {
    s++;
  }
  else if (*s == '-')
  {
    sign = -1;
    s++;
  }

  while ((*s >= '0') && (*s <= '9'))
  {
    value = value * 10.0f + (float)(*s - '0');
    s++;
    digits++;
  }

  if (*s == '.')
  {
    s++;
    while ((*s >= '0') && (*s <= '9'))
    {
      scale *= 0.1f;
      value += (float)(*s - '0') * scale;
      s++;
      digits++;
    }
  }

  if (digits == 0U)
  {
    return 0.0f;
  }

  *ok = 1U;
  return (sign > 0) ? value : -value;
}

/**
  * @brief  打印命令帮助。
  */
static void PrintHelp(void)
{
  printf(" 命令: S<rpm>  设定目标转速, 负数反转, 如 S120 / S-120\r\n");
  printf("       X       急停 (目标清零 + 失能)\r\n");
  printf("       E       使能闭环运行\r\n");
  printf("       P<kp>   修改比例系数, 如 P0.8\r\n");
  printf("       I<ki>   修改积分系数, 如 I6\r\n");
  printf("       D       重新执行编码器方向自检\r\n");
  printf("       R       立即回读一次状态\r\n");
  printf("       ?       显示本帮助\r\n");
  printf(" BLE GamePad: 数字模式 上/下键每次 +/-20rpm, 叉键急停\r\n");
  printf("              模拟模式 摇杆 radius(0~7)x20rpm, 上半圆正转/下半圆反转\r\n");
}

/**
  * @brief  根据 Dabble GamePad 状态控制电机（边沿触发，避免按住时重复累加）。
  */
static void HandleBleGamePad(void)
{
  static Dabble_GamePad_t prev = {0};
  static uint8_t prev_valid = 0U;
  Dabble_GamePad_t pad;
  uint16_t pressed = 0U;
  uint16_t prev_buttons = 0U;

  Dabble_GetGamePad(&pad);

  /* 叉键（任意模式）：按下边沿急停 */
  if (((pad.buttons & DABBLE_BTN_CROSS) != 0U) &&
      ((prev_valid == 0U) || ((prev.buttons & DABBLE_BTN_CROSS) == 0U)))
  {
    Motor_Stop();
    printf("# BLE STOP (CROSS)\r\n");
    prev = pad;
    prev_valid = 1U;
    return;
  }

  if (pad.mode == DABBLE_MODE_DIGITAL)
  {
    /* 数字模式只有按键变化时才发帧，连接后/由模拟切回后的第一帧可能就是按下帧；
     * 首帧或模式切换时把“上一状态”视为全部松开，避免丢掉第一次按键。 */
    if ((prev_valid != 0U) && (prev.mode == DABBLE_MODE_DIGITAL))
    {
      prev_buttons = prev.buttons;
    }
    pressed = (uint16_t)(pad.buttons & (uint16_t)(~prev_buttons));

    if ((pressed & DABBLE_BTN_UP) != 0U)
    {
      Motor_SetTargetRpm(Motor_GetTargetRpm() + BLE_RPM_STEP);
      Motor_Enable(1U);
      printf("# BLE target = %.1f rpm\r\n", Motor_GetTargetRpm());
    }
    if ((pressed & DABBLE_BTN_DOWN) != 0U)
    {
      Motor_SetTargetRpm(Motor_GetTargetRpm() - BLE_RPM_STEP);
      Motor_Enable(1U);
      printf("# BLE target = %.1f rpm\r\n", Motor_GetTargetRpm());
    }
  }
  else /* 模拟摇杆模式 */
  {
    float rpm = 0.0f;

    if ((pad.radius > 0U) && (pad.angle > 0U) && (pad.angle < 180U))
    {
      rpm = (float)pad.radius * BLE_RPM_PER_RADIUS;        /* 上半圆正转 */
    }
    else if ((pad.radius > 0U) && (pad.angle > 180U) && (pad.angle < 360U))
    {
      rpm = -((float)pad.radius * BLE_RPM_PER_RADIUS);     /* 下半圆反转 */
    }

    Motor_SetTargetRpm(rpm);
    if (rpm != 0.0f)
    {
      Motor_Enable(1U);
    }
  }

  prev = pad;
  prev_valid = 1U;
}

/**
  * @brief  执行一条串口命令（不区分大小写）。
  */
static void ProcessCommand(char *cmd)
{
  uint8_t ok = 0U;
  float   v;

  switch (cmd[0])
  {
    case 'S':
    case 's':
      v = ParseFloat(&cmd[1], &ok);
      if (ok != 0U)
      {
        Motor_SetTargetRpm(v);
        Motor_Enable(1U);
        printf("# RUN  target = %.1f rpm\r\n", Motor_GetTargetRpm());
      }
      else
      {
        printf("# ERR  用法: S<rpm>  例如 S120 / S-120\r\n");
      }
      break;

    case 'P':
    case 'p':
      v = ParseFloat(&cmd[1], &ok);
      if (ok != 0U)
      {
        Motor_SetGains(v, Motor_GetKi());
        printf("# Kp = %.2f\r\n", Motor_GetKp());
      }
      else
      {
        printf("# ERR  用法: P<kp>  例如 P0.8\r\n");
      }
      break;

    case 'I':
    case 'i':
      v = ParseFloat(&cmd[1], &ok);
      if (ok != 0U)
      {
        Motor_SetGains(Motor_GetKp(), v);
        printf("# Ki = %.2f\r\n", Motor_GetKi());
      }
      else
      {
        printf("# ERR  用法: I<ki>  例如 I6\r\n");
      }
      break;

    case 'X':
    case 'x':
      Motor_Stop();
      printf("# STOP\r\n");
      break;

    case 'E':
    case 'e':
      Motor_Enable(1U);
      printf("# RUN  target = %.1f rpm\r\n", Motor_GetTargetRpm());
      break;

    case 'D':
    case 'd':
      Motor_CalibrateDirection();
      printf("# dir = %+d  (1: 正转计数增加, -1: 已自动取反)\r\n",
             (int)Motor_GetDirectionSign());
      break;

    case 'R':
    case 'r':
      printf("T:%.1f,A:%.1f,PWM:%d\r\n",
             Motor_GetTargetRpm(), Motor_GetActualRpm(), (int)Motor_GetPwm());
      break;

    case '?':
      PrintHelp();
      break;

    default:
      printf("# ERR  未知命令 '%c'\r\n", cmd[0]);
      PrintHelp();
      break;
  }
}

/**
  * @brief  从串口环形缓冲取出字符拼成命令行，收到 \r 或 \n 即执行。
  * @note   需在主循环中反复调用。
  */
static void PollCommands(void)
{
  uint8_t ch;

  while (Uart_ReadByte(&ch) != 0U)
  {
    if ((ch == '\r') || (ch == '\n'))
    {
      if (s_cmd_len > 0U)
      {
        s_cmd_line[s_cmd_len] = '\0';
        ProcessCommand(s_cmd_line);
        s_cmd_len = 0U;
      }
    }
    else if ((ch == 8U) || (ch == 127U))          /* 退格 */
    {
      if (s_cmd_len > 0U)
      {
        s_cmd_len--;
      }
    }
    else if (s_cmd_len < (CMD_LINE_MAX - 1U))
    {
      s_cmd_line[s_cmd_len] = (char)ch;
      s_cmd_len++;
    }
    else
    {
      /* 超长命令直接丢弃，等待换行 */
    }
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
