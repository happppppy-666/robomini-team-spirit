#include "gimbal_app.h"
#include "gimbal_config.h"
#include "servo.h"
#include "stm32f4xx_hal.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI_F 3.14159265358979323846f

static int g_checks;
static int g_failures;

#define CHECK(cond)                                                     \
  do {                                                                  \
    g_checks++;                                                         \
    if (!(cond)) {                                                      \
      g_failures++;                                                     \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);            \
    }                                                                   \
  } while (0)

static void CheckNear(float actual, float expected, float tolerance,
                      const char *expr, int line) {
  float d = actual - expected;
  g_checks++;
  if ((d < -tolerance) || (d > tolerance)) {
    g_failures++;
    printf("FAIL %s:%d: %s actual=%.4f expected=%.4f tol=%.4f\n", __FILE__,
           line, expr, (double)actual, (double)expected, (double)tolerance);
  }
}

#define CHECK_NEAR(actual, expected, tolerance) \
  CheckNear((actual), (expected), (tolerance), #actual, __LINE__)

#define MAX_REPLIES 16
#define REPLY_SIZE 192
static char g_replies[MAX_REPLIES][REPLY_SIZE];
static int g_reply_count;

static void CaptureReply(const char *text, uint16_t len) {
  if (g_reply_count < MAX_REPLIES) {
    size_t n = (len < (REPLY_SIZE - 1U)) ? (size_t)len : (REPLY_SIZE - 1U);
    memcpy(g_replies[g_reply_count], text, n);
    g_replies[g_reply_count][n] = '\0';
  }
  g_reply_count++;
}

static int LastReplyContains(const char *needle) {
  if ((g_reply_count <= 0) || (g_reply_count > MAX_REPLIES)) {
    return 0;
  }
  return strstr(g_replies[g_reply_count - 1], needle) != NULL;
}

static void ResetReplyCapture(void) {
  memset(g_replies, 0, sizeof(g_replies));
  g_reply_count = 0;
}

static void ResetAll(void) {
  mock_hal_reset();
  ResetReplyCapture();
  Gimbal_Init(CaptureReply);
  servo_init();
}

static void SendTerminal(const char *s) {
  Gimbal_OnTerminalData((const uint8_t *)s, (uint8_t)strlen(s));
}

static void RunServoTicks(int n) {
  int i;
  for (i = 0; i < n; i++) {
    servo_task();
  }
}

static gimbal_pad_t AnalogPad(uint16_t angle, uint8_t radius) {
  gimbal_pad_t p;
  p.mode = GIMBAL_PAD_ANALOG;
  p.buttons = 0U;
  p.angle = angle;
  p.radius = radius;
  return p;
}

static gimbal_pad_t DigitalPad(uint16_t buttons) {
  gimbal_pad_t p;
  p.mode = GIMBAL_PAD_DIGITAL;
  p.buttons = buttons;
  p.angle = 0U;
  p.radius = 0U;
  return p;
}

static void TestServoBoot(void) {
  ResetAll();

  CHECK(mock_hal_pwm_started(TIM_CHANNEL_1) == 1);
  CHECK(mock_hal_pwm_started(TIM_CHANNEL_2) == 1);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f, 0.001f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f, 0.001f);
  CHECK_NEAR(servo_get_angle(SERVO_YAW), 90.0f, 0.001f);
  CHECK_NEAR(servo_get_angle(SERVO_PITCH), 90.0f, 0.001f);
  CHECK(mock_hal_get_ccr(TIM_CHANNEL_1) == 1500U);
  CHECK(mock_hal_get_ccr(TIM_CHANNEL_2) == 1500U);
  CHECK(servo_angle_to_us(90.0f) == 1500U);
  CHECK(servo_angle_to_us(180.0f) == 2500U);
}

static void TestTerminalExactAnglesAndSlew(void) {
  ResetAll();

  SendTerminal("S,1,30\n");
  CHECK(g_reply_count == 1);
  CHECK(strcmp(g_replies[0], "OK YAW=30.0 PITCH=90.0\r\n") == 0);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 30.0f, 0.001f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f, 0.001f);
  /* 立即设目标只更新 target；真正的平滑转动由云台 TIM7 节拍调用的 servo_task 完成。 */
  CHECK_NEAR(servo_get_angle(SERVO_YAW), 90.0f, 0.001f);
  CHECK(mock_hal_get_ccr(TIM_CHANNEL_1) == 1500U);

  RunServoTicks(39);
  CHECK_NEAR(servo_get_angle(SERVO_YAW), 31.5f, 0.01f);
  CHECK(mock_hal_get_ccr(TIM_CHANNEL_1) == 850U); /* 31.5° -> 850 us */

  RunServoTicks(1);
  CHECK_NEAR(servo_get_angle(SERVO_YAW), 30.0f, 0.001f);
  CHECK_NEAR(servo_get_angle(SERVO_PITCH), 90.0f, 0.001f);
  CHECK(mock_hal_get_ccr(TIM_CHANNEL_1) == 833U);

  SendTerminal("S,2,120\r\n");
  CHECK(g_reply_count == 2);
  CHECK(strcmp(g_replies[1], "OK YAW=30.0 PITCH=120.0\r\n") == 0);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 120.0f, 0.001f);
  RunServoTicks(20);
  CHECK_NEAR(servo_get_angle(SERVO_PITCH), 120.0f, 0.001f);
  CHECK(mock_hal_get_ccr(TIM_CHANNEL_2) == 1833U);

  SendTerminal("S,0,90\r\n");
  CHECK(g_reply_count == 3);
  CHECK(strcmp(g_replies[2], "OK CENTER YAW=90.0 PITCH=90.0\r\n") == 0);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f, 0.001f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f, 0.001f);

  SendTerminal("CENTER\r\n");
  CHECK(g_reply_count == 4);
  CHECK(strcmp(g_replies[3], "OK CENTER YAW=90.0 PITCH=90.0\r\n") == 0);
}

static void TestTerminalNoNewlineAndCase(void) {
  ResetAll();

  /* Dabble App 的一次发送通常不带换行，帧结束就执行。 */
  SendTerminal("S,1,45");
  CHECK(g_reply_count == 1);
  CHECK(LastReplyContains("OK YAW=45.0 PITCH=90.0"));
  CHECK_NEAR(servo_get_target(SERVO_YAW), 45.0f, 0.001f);

  SendTerminal("s,2,135.5");
  CHECK(LastReplyContains("OK YAW=45.0 PITCH=135.5"));
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 135.5f, 0.001f);

  SendTerminal("center");
  CHECK(LastReplyContains("OK CENTER YAW=90.0 PITCH=90.0"));
  CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f, 0.001f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f, 0.001f);

  SendTerminal("S,0");
  CHECK(LastReplyContains("OK CENTER YAW=90.0 PITCH=90.0"));

  SendTerminal("   \r\n");
  CHECK(g_reply_count == 4); /* 空行不产生回复 */
}

static void TestTerminalLimitsAndErrors(void) {
  ResetAll();

  SendTerminal("S,1,999");
  CHECK_NEAR(servo_get_target(SERVO_YAW), GIMBAL_YAW_MAX_DEG, 0.001f);
  CHECK(LastReplyContains("YAW=175.0"));

  SendTerminal("S,1,-50");
  CHECK_NEAR(servo_get_target(SERVO_YAW), GIMBAL_YAW_MIN_DEG, 0.001f);
  CHECK(LastReplyContains("YAW=5.0"));

  SendTerminal("S,2,4.5");
  CHECK_NEAR(servo_get_target(SERVO_PITCH), GIMBAL_PITCH_MIN_DEG, 0.001f);

  SendTerminal("S,2,176");
  CHECK_NEAR(servo_get_target(SERVO_PITCH), GIMBAL_PITCH_MAX_DEG, 0.001f);

  /* 错误输入不能改变目标角。 */
  {
    float yaw_before = servo_get_target(SERVO_YAW);
    float pitch_before = servo_get_target(SERVO_PITCH);

    SendTerminal("S,1,abc");
    CHECK(LastReplyContains("ERR BAD ANGLE"));
    SendTerminal("S,3,30");
    CHECK(LastReplyContains("ERR BAD CHANNEL"));
    SendTerminal("S,1");
    CHECK(LastReplyContains("ERR BAD FORMAT"));
    SendTerminal("S,1,30xyz");
    CHECK(LastReplyContains("ERR BAD ANGLE"));
    SendTerminal("S,0,abc");
    CHECK(LastReplyContains("ERR BAD ANGLE"));
    SendTerminal("HELLO");
    CHECK(LastReplyContains("ERR UNKNOWN CMD"));
    SendTerminal("GIMBAL MAYBE");
    CHECK(LastReplyContains("ERR USE GIMBAL ON OR GIMBAL OFF"));

    CHECK_NEAR(servo_get_target(SERVO_YAW), yaw_before, 0.001f);
    CHECK_NEAR(servo_get_target(SERVO_PITCH), pitch_before, 0.001f);
  }
}

static void TestMultipleCommandsAndStatus(void) {
  ResetAll();

  SendTerminal("S,1,30\r\nS,2,120\r\nSTATUS\r\n");
  CHECK(g_reply_count == 3);
  CHECK(strcmp(g_replies[0], "OK YAW=30.0 PITCH=90.0\r\n") == 0);
  CHECK(strcmp(g_replies[1], "OK YAW=30.0 PITCH=120.0\r\n") == 0);
  CHECK(strstr(g_replies[2], "STATUS GAMEPAD=MOTOR") != NULL);
  CHECK(strstr(g_replies[2], "YAW T=30.0 A=90.0") != NULL);
  CHECK(strstr(g_replies[2], "PITCH T=120.0 A=90.0") != NULL);

  RunServoTicks(40);
  SendTerminal("STATUS");
  CHECK(strstr(g_replies[g_reply_count - 1], "YAW T=30.0 A=30.0") != NULL);
  CHECK(strstr(g_replies[g_reply_count - 1], "PITCH T=120.0 A=120.0") != NULL);
}

static void TestBackspaceAndOverflow(void) {
  char long_line[80];
  float yaw_before;

  ResetAll();

  SendTerminal("S,1,305\b");
  CHECK(g_reply_count == 1);
  CHECK(LastReplyContains("OK YAW=30.0 PITCH=90.0"));
  CHECK_NEAR(servo_get_target(SERVO_YAW), 30.0f, 0.001f);

  yaw_before = servo_get_target(SERVO_YAW);
  memset(long_line, 'A', sizeof(long_line) - 1U);
  long_line[sizeof(long_line) - 1U] = '\0';
  SendTerminal(long_line);
  CHECK(LastReplyContains("ERR LINE TOO LONG"));
  CHECK_NEAR(servo_get_target(SERVO_YAW), yaw_before, 0.001f);

  /* 超长行之后应能恢复。 */
  SendTerminal("S,1,60");
  CHECK(LastReplyContains("OK YAW=60.0 PITCH=90.0"));
  CHECK_NEAR(servo_get_target(SERVO_YAW), 60.0f, 0.001f);
}

static void TestGamepadOwnershipAndAnalog(void) {
  gimbal_pad_t p;

  ResetAll();
  CHECK(Gimbal_GamepadActive() == 0U);

  /* 未接管时，云台完全忽略 Gamepad，不影响电机原有逻辑。 */
  p = AnalogPad(0U, 7U);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f, 0.001f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f, 0.001f);

  SendTerminal("gimbal on");
  CHECK(Gimbal_GamepadActive() == 1U);
  CHECK(LastReplyContains("OK GAMEPAD=GIMBAL"));

  p = AnalogPad(0U, 7U); /* 右满杆 */
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 175.0f, 0.01f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f, 0.01f);

  p = AnalogPad(90U, 7U); /* 上满杆 */
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f, 0.01f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 175.0f, 0.01f);

  p = AnalogPad(180U, 7U); /* 左满杆 */
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 5.0f, 0.01f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f, 0.01f);

  p = AnalogPad(270U, 7U); /* 下满杆 */
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f, 0.01f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 5.0f, 0.01f);

  p = AnalogPad(45U, 3U); /* 半径 3/7，45° 斜向 */
  Gimbal_HandleGamepad(&p);
  {
    float nx = (3.0f / 7.0f) * cosf(45.0f * PI_F / 180.0f);
    CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f + nx * 85.0f, 0.05f);
    CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f + nx * 85.0f, 0.05f);
  }

  p = AnalogPad(123U, 0U); /* 松杆回中 */
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f, 0.01f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f, 0.01f);

  SendTerminal("GIMBAL");
  CHECK(LastReplyContains("GAMEPAD=GIMBAL"));

  SendTerminal("GIMBAL OFF");
  CHECK(Gimbal_GamepadActive() == 0U);
  CHECK(LastReplyContains("OK GAMEPAD=MOTOR"));
  p = AnalogPad(0U, 7U);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f, 0.01f);

  SendTerminal("STATUS");
  CHECK(LastReplyContains("STATUS GAMEPAD=MOTOR"));
}

static void TestGamepadDigital(void) {
  gimbal_pad_t p;
  int i;

  ResetAll();
  SendTerminal("GIMBAL ON");

  p = DigitalPad(GIMBAL_BTN_RIGHT);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 95.0f, 0.001f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f, 0.001f);

  /* 按住/重复帧不重复累加。 */
  Gimbal_HandleGamepad(&p);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 95.0f, 0.001f);

  p = DigitalPad(0U);
  Gimbal_HandleGamepad(&p);
  p = DigitalPad(GIMBAL_BTN_RIGHT);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 100.0f, 0.001f);

  p = DigitalPad(GIMBAL_BTN_LEFT);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 95.0f, 0.001f);

  p = DigitalPad(GIMBAL_BTN_UP);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 95.0f, 0.001f);

  p = DigitalPad(GIMBAL_BTN_DOWN);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f, 0.001f);

  p = DigitalPad(GIMBAL_BTN_UP | GIMBAL_BTN_RIGHT);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 100.0f, 0.001f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 95.0f, 0.001f);

  p = DigitalPad(0U);
  Gimbal_HandleGamepad(&p);
  p = DigitalPad(GIMBAL_BTN_START);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f, 0.001f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f, 0.001f);

  p = DigitalPad(0U);
  Gimbal_HandleGamepad(&p);
  p = DigitalPad(GIMBAL_BTN_RIGHT);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 95.0f, 0.001f);
  p = DigitalPad(GIMBAL_BTN_CROSS);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f, 0.001f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 90.0f, 0.001f);
  p = DigitalPad(0U);
  Gimbal_HandleGamepad(&p);

  /* 边界限幅：连续按 RIGHT/UP 最多到 175°，不会到 180°。 */
  for (i = 0; i < 30; i++) {
    p = DigitalPad(GIMBAL_BTN_RIGHT);
    Gimbal_HandleGamepad(&p);
    p = DigitalPad(0U);
    Gimbal_HandleGamepad(&p);
  }
  CHECK_NEAR(servo_get_target(SERVO_YAW), GIMBAL_YAW_MAX_DEG, 0.001f);

  for (i = 0; i < 30; i++) {
    p = DigitalPad(GIMBAL_BTN_UP);
    Gimbal_HandleGamepad(&p);
    p = DigitalPad(0U);
    Gimbal_HandleGamepad(&p);
  }
  CHECK_NEAR(servo_get_target(SERVO_PITCH), GIMBAL_PITCH_MAX_DEG, 0.001f);

  for (i = 0; i < 60; i++) {
    p = DigitalPad(GIMBAL_BTN_LEFT);
    Gimbal_HandleGamepad(&p);
    p = DigitalPad(0U);
    Gimbal_HandleGamepad(&p);
  }
  CHECK_NEAR(servo_get_target(SERVO_YAW), GIMBAL_YAW_MIN_DEG, 0.001f);

  /* 模拟切回数字：首帧按下应产生上升沿。 */
  p = AnalogPad(90U, 7U);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f, 0.01f);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 175.0f, 0.01f);
  p = DigitalPad(GIMBAL_BTN_DOWN);
  Gimbal_HandleGamepad(&p);
  CHECK_NEAR(servo_get_target(SERVO_PITCH), 170.0f, 0.01f);
}

static void TestSlewMonotonicAndSafeDefault(void) {
  int i;
  float prev;
  ResetAll();

  SendTerminal("S,1,175");
  prev = servo_get_angle(SERVO_YAW);
  for (i = 0; i < 80; i++) {
    float now;
    servo_task();
    now = servo_get_angle(SERVO_YAW);
    CHECK(now >= prev - 0.0001f);
    CHECK(now - prev <= 1.5001f);
    prev = now;
  }
  CHECK_NEAR(servo_get_angle(SERVO_YAW), 175.0f, 0.001f);
  CHECK(mock_hal_get_ccr(TIM_CHANNEL_1) == servo_angle_to_us(175.0f));
}

static void TestExplicitGamepadActivation(void) {
  gimbal_pad_t pad = DigitalPad(GIMBAL_BTN_RIGHT);

  ResetAll();
  CHECK(Gimbal_GamepadActive() == 0U);
  Gimbal_HandleGamepad(&pad);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 90.0f, 0.001f);

  /* 仅云台调试固件在初始化时使用：无需先发 GIMBAL ON。 */
  Gimbal_SetGamepadActive(1U);
  CHECK(Gimbal_GamepadActive() == 1U);
  Gimbal_HandleGamepad(&pad);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 95.0f, 0.001f);

  Gimbal_SetGamepadActive(0U);
  CHECK(Gimbal_GamepadActive() == 0U);
  Gimbal_HandleGamepad(&pad);
  CHECK_NEAR(servo_get_target(SERVO_YAW), 95.0f, 0.001f);
}

int main(void) {
  TestServoBoot();
  TestTerminalExactAnglesAndSlew();
  TestTerminalNoNewlineAndCase();
  TestTerminalLimitsAndErrors();
  TestMultipleCommandsAndStatus();
  TestBackspaceAndOverflow();
  TestGamepadOwnershipAndAnalog();
  TestGamepadDigital();
  TestSlewMonotonicAndSafeDefault();
  TestExplicitGamepadActivation();

  printf("checks=%d failures=%d\n", g_checks, g_failures);
  return (g_failures == 0) ? 0 : 1;
}
