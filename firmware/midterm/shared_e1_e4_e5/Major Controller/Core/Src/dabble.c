/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    dabble.c
  * @brief   Dabble 库 GamePad 模块解析（从 USART3 / ESP32-S3 蓝牙透传读取）
  *
  * 协议帧格式： 0xFF | ModuleID | FuncID | ArgCount | ArgLen0 | Data0... | ... | 0x00
  *   参考 STEMpedia DabbleESP32 官方库 DabbleESP32.cpp::processInput()
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "dabble.h"
#include "usart.h"

/* USER CODE BEGIN 0 */
#define DABBLE_ARG_COUNT_MAX     8U     /* 单帧最大参数个数（保护） */
#define DABBLE_ARG_LEN_MAX       64U    /* 单参数最大长度（保护） */
#define DABBLE_GP_DATA_LEN       2U     /* GamePad 参数固定长度 */
#define DABBLE_FRAME_TIMEOUT_MS  100U   /* 半帧超时复位时间 */

typedef enum {
  RX_IDLE = 0,
  RX_MODULE,
  RX_FUNCTION,
  RX_ARG_COUNT,
  RX_ARG_LEN,
  RX_ARG_DATA,
  RX_END
} DabbleRxState_t;

static DabbleRxState_t s_state = RX_IDLE;
static uint8_t  s_module = 0U;
static uint8_t  s_function = 0U;
static uint8_t  s_arg_count = 0U;
static uint8_t  s_arg_index = 0U;
static uint8_t  s_arg_len = 0U;
static uint8_t  s_arg_pos = 0U;
static uint8_t  s_first_arg_len = 0U;
static uint8_t  s_arg0[DABBLE_GP_DATA_LEN];
static uint32_t s_last_byte_tick = 0U;
static Dabble_GamePad_t s_pad;

/* USER CODE END 0 */

/* USER CODE BEGIN 1 */

/**
  * @brief  复位当前帧解析状态。
  */
static void Dabble_ResetFrame(void)
{
  s_state = RX_IDLE;
  s_module = 0U;
  s_function = 0U;
  s_arg_count = 0U;
  s_arg_index = 0U;
  s_arg_len = 0U;
  s_arg_pos = 0U;
  s_first_arg_len = 0U;
}

/**
  * @brief  根据解析完成的帧更新 GamePad 状态。
  */
static void Dabble_DispatchFrame(void)
{
  uint8_t second;

  if ((s_module != DABBLE_MODULE_GAMEPAD) ||
      (s_arg_count < 1U) ||
      (s_first_arg_len < DABBLE_GP_DATA_LEN))
  {
    return;
  }

  second = s_arg0[1];

  if (s_function == DABBLE_FUNC_DIGITAL)
  {
    s_pad.mode    = DABBLE_MODE_DIGITAL;
    s_pad.buttons = (uint16_t)(((uint16_t)second << 8) | (uint16_t)s_arg0[0]);
    s_pad.angle   = 0U;
    s_pad.radius  = 0U;
  }
  else if (s_function == DABBLE_FUNC_ANALOG)
  {
    s_pad.mode    = DABBLE_MODE_ANALOG;
    s_pad.buttons = (uint16_t)s_arg0[0];          /* 模拟模式下 high byte 是摇杆数据，不能当方向键 */
    s_pad.angle   = (uint16_t)(((uint16_t)(second >> 3)) * 15U);
    s_pad.radius  = (uint8_t)(second & 0x07U);
  }
  else
  {
    /* GAMEPAD_ACCL 等其它功能：仅保留功能键，避免误用旧摇杆值 */
    s_pad.mode    = DABBLE_MODE_ANALOG;
    s_pad.buttons = (uint16_t)s_arg0[0];
    s_pad.angle   = 0U;
    s_pad.radius  = 0U;
  }
}

/**
  * @brief  向状态机送入一个字节。
  */
static void Dabble_FeedByte(uint8_t byte)
{
  s_last_byte_tick = HAL_GetTick();

  switch (s_state)
  {
    case RX_IDLE:
      if (byte == 0xFFU)
      {
        Dabble_ResetFrame();
        s_state = RX_MODULE;
      }
      break;

    case RX_MODULE:
      if (byte == 0xFFU)
      {
        /* 连续 0xFF：继续等待 ModuleID */
        break;
      }
      s_module = byte;
      s_state  = RX_FUNCTION;
      break;

    case RX_FUNCTION:
      s_function = byte;
      s_state    = RX_ARG_COUNT;
      break;

    case RX_ARG_COUNT:
      if (byte > DABBLE_ARG_COUNT_MAX)
      {
        if (byte == 0xFFU)
        {
          Dabble_ResetFrame();
          s_state = RX_MODULE;
        }
        else
        {
          Dabble_ResetFrame();
        }
        break;
      }
      s_arg_count = byte;
      s_arg_index = 0U;
      if (byte == 0U)
      {
        s_arg_len = 0U;
        s_arg_pos = 0U;
        s_state   = RX_END;
      }
      else
      {
        s_state = RX_ARG_LEN;
      }
      break;

    case RX_ARG_LEN:
      if (byte > DABBLE_ARG_LEN_MAX)
      {
        if (byte == 0xFFU)
        {
          Dabble_ResetFrame();
          s_state = RX_MODULE;
        }
        else
        {
          Dabble_ResetFrame();
        }
        break;
      }
      s_arg_len = byte;
      s_arg_pos = 0U;
      if (s_arg_index == 0U)
      {
        s_first_arg_len = byte;
      }
      if (byte == 0U)
      {
        s_arg_index++;
        s_state = (s_arg_index >= s_arg_count) ? RX_END : RX_ARG_LEN;
      }
      else
      {
        s_state = RX_ARG_DATA;
      }
      break;

    case RX_ARG_DATA:
      if ((s_arg_index == 0U) && (s_arg_pos < DABBLE_GP_DATA_LEN))
      {
        s_arg0[s_arg_pos] = byte;
      }
      s_arg_pos++;
      if (s_arg_pos >= s_arg_len)
      {
        s_arg_index++;
        s_state = (s_arg_index >= s_arg_count) ? RX_END : RX_ARG_LEN;
      }
      break;

    case RX_END:
      if (byte == 0x00U)
      {
        Dabble_DispatchFrame();
        Dabble_ResetFrame();
      }
      else if (byte == 0xFFU)
      {
        Dabble_ResetFrame();
        s_state = RX_MODULE;
      }
      else
      {
        Dabble_ResetFrame();
      }
      break;

    default:
      Dabble_ResetFrame();
      break;
  }
}

void Dabble_Init(void)
{
  Dabble_ResetFrame();
  s_arg0[0] = 0U;
  s_arg0[1] = 0U;
  s_last_byte_tick = HAL_GetTick();
  s_pad.buttons = 0U;
  s_pad.angle   = 0U;
  s_pad.radius  = 0U;
  s_pad.mode    = DABBLE_MODE_DIGITAL;
}

void Dabble_Process(void)
{
  uint8_t byte;

  while (Ble_ReadByte(&byte) != 0U)
  {
    Dabble_FeedByte(byte);
  }

  if ((s_state != RX_IDLE) &&
      ((HAL_GetTick() - s_last_byte_tick) > DABBLE_FRAME_TIMEOUT_MS))
  {
    Dabble_ResetFrame();
  }
}

void Dabble_GetGamePad(Dabble_GamePad_t *pad)
{
  if (pad != NULL)
  {
    *pad = s_pad;
  }
}

/* USER CODE END 1 */
