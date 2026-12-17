#ifndef GIMBAL_CONFIG_H
#define GIMBAL_CONFIG_H

/*
 * 可按实物修改的云台参数。
 * 默认按 task03 调试文档建议留 5° 机械余量；标定后仍可再收紧。
 * 本文件是云台模块唯一的参数入口（原 Core/Inc/config.h 里的 SERVO_* 已迁到这里）。
 */

/* ---- 舵机 PWM 与机械行程（servo.c 使用） ---- */
#define SERVO_ANGLE_MIN_DEG         0.0f
#define SERVO_ANGLE_MAX_DEG         180.0f
#define SERVO_CENTER_DEG            90.0f

/* 脉宽标定：先按通用值 500~2500 us 起步，实测后再修改。 */
#define SERVO_MIN_US                500.0f
#define SERVO_MAX_US                2500.0f

/* 限速：每 10 ms 最多转多少度 (1.5 度/拍 = 150 度/秒)。 */
#define SERVO_MAX_DEG_PER_TICK      1.5f

/* ---- 云台应用层角度范围 ---- */
#define GIMBAL_YAW_MIN_DEG          5.0f
#define GIMBAL_YAW_MAX_DEG          175.0f
#define GIMBAL_YAW_CENTER_DEG       90.0f

#define GIMBAL_PITCH_MIN_DEG        5.0f
#define GIMBAL_PITCH_MAX_DEG        175.0f
#define GIMBAL_PITCH_CENTER_DEG     90.0f

/* 装机方向相反时把对应轴改为 1（同时影响摇杆和方向键）。 */
#define GIMBAL_YAW_INVERT           0
#define GIMBAL_PITCH_INVERT         0

/* 数字手柄方向键每次按下转动的角度。 */
#define GIMBAL_BUTTON_STEP_DEG      5.0f

/* 终端单行命令缓冲（含结尾 NUL）；超过会回复 ERR LINE TOO LONG。 */
#define GIMBAL_LINE_MAX             48U

#endif /* GIMBAL_CONFIG_H */
