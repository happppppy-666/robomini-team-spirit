#include "servo.h"
#include "gimbal_config.h"
#include "servo_platform.h"   /* htim3 由云台平台层声明 */

/* 每轴的独立参数：通道、机械中位微调、行程限位 */
typedef struct {
  uint32_t channel;
  float    target;    /* 目标角，由命令写入 */
  float    current;   /* 实际输出角，按限速一步步逼近 target */
  float    offset;    /* 机械中位微调，单位度，正数=整体往大角偏 */
  float    min_deg;   /* 行程下限，防止顶死堵转发热 */
  float    max_deg;   /* 行程上限 */
} servo_ch_t;

static servo_ch_t s_ch[SERVO_COUNT] = {
  { TIM_CHANNEL_1, SERVO_CENTER_DEG, SERVO_CENTER_DEG, 0.0f, SERVO_ANGLE_MIN_DEG, SERVO_ANGLE_MAX_DEG },
  { TIM_CHANNEL_2, SERVO_CENTER_DEG, SERVO_CENTER_DEG, 0.0f, SERVO_ANGLE_MIN_DEG, SERVO_ANGLE_MAX_DEG },
};

static float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

/* 角度 → 脉宽(us)。TIM3 的 PSC=83，计数器 1MHz，1 个计数正好是 1us，
   所以 CCR 写成微秒数即可，不需要再换算 */
uint32_t servo_angle_to_us(float deg) {
  deg = clampf(deg, SERVO_ANGLE_MIN_DEG, SERVO_ANGLE_MAX_DEG);
  return (uint32_t)(SERVO_MIN_US +
                    deg * (SERVO_MAX_US - SERVO_MIN_US) /
                    (SERVO_ANGLE_MAX_DEG - SERVO_ANGLE_MIN_DEG));
}

static void servo_write(uint8_t i, float deg) {
  float d = clampf(deg + s_ch[i].offset, s_ch[i].min_deg, s_ch[i].max_deg);
  __HAL_TIM_SET_COMPARE(&htim3, s_ch[i].channel, servo_angle_to_us(d));
}

void servo_init(void) {
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);   /* PA6 = 偏航轴 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);   /* PA7 = 俯仰轴 */

  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    s_ch[i].target  = SERVO_CENTER_DEG;
    s_ch[i].current = SERVO_CENTER_DEG;
    servo_write(i, SERVO_CENTER_DEG);         /* 上电先给中位，避免猛甩 */
  }
}

void servo_set_angle(servo_id_t id, float deg) {
  if (id >= SERVO_COUNT) return;
  s_ch[id].target = clampf(deg, s_ch[id].min_deg, s_ch[id].max_deg);
}

float servo_get_target(servo_id_t id) {
  return (id < SERVO_COUNT) ? s_ch[id].target : 0.0f;
}

float servo_get_angle(servo_id_t id) {
  return (id < SERVO_COUNT) ? s_ch[id].current : 0.0f;
}

void servo_center(void) {
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    servo_set_angle((servo_id_t)i, SERVO_CENTER_DEG);
  }
}

/* 由云台模块自己的 TIM7 10ms 中断调用：每拍最多走 SERVO_MAX_DEG_PER_TICK 度，
   把"瞬间跳变"变成"平滑转动"，既保护齿轮也压住启动电流 */
void servo_task(void) {
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    float err = s_ch[i].target - s_ch[i].current;
    if (err >  SERVO_MAX_DEG_PER_TICK) err =  SERVO_MAX_DEG_PER_TICK;
    if (err < -SERVO_MAX_DEG_PER_TICK) err = -SERVO_MAX_DEG_PER_TICK;
    if (err != 0.0f) {
      s_ch[i].current += err;
      servo_write(i, s_ch[i].current);
    }
  }
}
