# Major Controller 接入点（示意）

下面是当前 `main.c` 中云台相关接线位置，**不是可直接粘贴的完整文件**：

```c
/* 初始化顺序：Dabble_Init() 会清空回调 */
Dabble_Init();
#if APP_ENABLE_GIMBAL
Dabble_SetTerminalHandler(Gimbal_Module_OnTerminalData);
#endif

#if APP_ENABLE_GIMBAL
Gimbal_Module_Init();          /* TIM3 PWM + TIM7 中断都只属于云台 */
#endif

/* while (1) */
Dabble_Process();              /* USART3 收帧 */
HandleBleInputs();             /* Gamepad 归属仲裁，见下 */
```

```c
/* Core/Src/stm32f4xx_it.c：TIM7 只分发 */
#if APP_ENABLE_GIMBAL
void TIM7_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&htim7);
}
#endif
```

```c
/* main.c：全工程唯一的 HAL 定时器回调 */
#if APP_ENABLE_MOTOR || APP_ENABLE_GIMBAL
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
#if APP_ENABLE_MOTOR
  if (htim->Instance == TIM6)
  {
    Motor_App_TimerTick();
  }
#endif
#if APP_ENABLE_GIMBAL
  if (htim->Instance == TIM7)
  {
    Gimbal_Module_TimerTick();
  }
#endif
}
#endif
```

Gamepad 归属由 `main.c::HandleBleInputs()` 负责：用
`Gimbal_Module_GamepadActive()` 判断归属；通过
`Dabble_GetGamepadFrameCount()` 只在收到新帧时调用对应模块。归属从电机切到
云台时，顶层调用 `Motor_App_SetGamepadEnabled(0)` 停止电机消费；切回时调用
`Motor_App_SetGamepadEnabled(1)`，由电机模块等待手柄回中后再恢复。

云台与电机的具体资源边界、完整接线和帧格式见：

- `docs/云台和Dabble连接原理.md`
- `docs/云台模块接入与调试.md`
