# 云台定时器配置

## TIM3：两轴舵机 PWM（50 Hz）

```text
Prescaler = 83（84 MHz → 1 MHz，1 计数 = 1 µs）
Counter Period = 19999（20 ms = 50 Hz）
Channel1 = PWM CH1（PA6，YAW）
Channel2 = PWM CH2（PA7，PITCH）
Pulse 初值 = 0，servo_init() 启动后写 1500 µs（中位 90°）
```

## TIM7：云台限速节拍（10 ms）

```text
Prescaler = 8399（84 MHz → 10 kHz）
Counter Period = 99（100 个计数 = 10 ms）
中断优先级 = 3（低于电机 TIM6 的 2）
由 Gimbal_Module_Init() 调用 HAL_TIM_Base_Start_IT(&htim7) 启动
中断函数 TIM7_IRQHandler() 在 Core/Src/stm32f4xx_it.c
```

TIM7 只调用 `servo_task()`，不再使用电机 TIM6。
