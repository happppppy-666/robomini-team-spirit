#include "gimbal_app.h"
#include "gimbal_config.h"
#include "servo.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define GIMBAL_PI_F             3.14159265358979323846f
#define GIMBAL_JOY_RADIUS_MAX   7.0f

static gimbal_reply_fn s_reply;
static char     s_line[GIMBAL_LINE_MAX];
static uint8_t  s_line_len;
static uint8_t  s_line_overflow;
static uint8_t  s_gamepad_active;
static uint16_t s_prev_buttons;
static uint8_t  s_prev_valid;

/* ------------------------------------------------------------------------- */
/* Small string / number helpers (no strtof / sscanf, Keil MicroLIB friendly) */
/* ------------------------------------------------------------------------- */

static const char *SkipSpaces(const char *p) {
  while ((*p == ' ') || (*p == '\t')) {
    p++;
  }
  return p;
}

static char *TrimInPlace(char *s) {
  size_t n;
  while ((*s == ' ') || (*s == '\t')) {
    s++;
  }
  n = strlen(s);
  while ((n > 0U) && ((s[n - 1U] == ' ') || (s[n - 1U] == '\t'))) {
    s[--n] = '\0';
  }
  return s;
}

static char UpperAscii(char c) {
  if ((c >= 'a') && (c <= 'z')) {
    return (char)(c - 'a' + 'A');
  }
  return c;
}

static int StringEqualsIgnoreCase(const char *a, const char *b) {
  while ((*a != '\0') && (*b != '\0')) {
    if (UpperAscii(*a) != UpperAscii(*b)) {
      return 0;
    }
    a++;
    b++;
  }
  return (*a == '\0') && (*b == '\0');
}

static int ParseIntStrict(const char **pp, int *out) {
  const char *p = SkipSpaces(*pp);
  int value = 0;
  int digits = 0;

  while ((*p >= '0') && (*p <= '9')) {
    digits++;
    if (value < 10000) {
      value = value * 10 + (int)(*p - '0');
    }
    p++;
  }
  if (digits == 0) {
    return 0;
  }
  *pp = p;
  *out = value;
  return 1;
}

static int ParseFloatStrict(const char **pp, float *out) {
  const char *p = SkipSpaces(*pp);
  float value = 0.0f;
  float scale = 0.1f;
  int sign = 1;
  int digits = 0;

  if (*p == '+') {
    p++;
  } else if (*p == '-') {
    sign = -1;
    p++;
  }
  while ((*p >= '0') && (*p <= '9')) {
    digits++;
    if (value < 100000.0f) {
      value = value * 10.0f + (float)(*p - '0');
    }
    p++;
  }
  if (*p == '.') {
    p++;
    while ((*p >= '0') && (*p <= '9')) {
      digits++;
      if (value < 100000.0f) {
        value += (float)(*p - '0') * scale;
      }
      scale *= 0.1f;
      p++;
    }
  }
  if (digits == 0) {
    return 0;
  }
  *pp = p;
  *out = (sign > 0) ? value : -value;
  return 1;
}

/* ------------------------------------------------------------------------- */
/* Replies                                                                   */
/* ------------------------------------------------------------------------- */

static void ReplyRaw(const char *text) {
  if ((s_reply != NULL) && (text != NULL)) {
    s_reply(text, (uint16_t)strlen(text));
  }
}

static int AngleToTenths(float deg) {
  return (deg >= 0.0f) ? (int)(deg * 10.0f + 0.5f)
                       : (int)(deg * 10.0f - 0.5f);
}

static void ReplyTargets(const char *prefix) {
  char msg[96];
  int yaw10 = AngleToTenths(servo_get_target(SERVO_YAW));
  int pitch10 = AngleToTenths(servo_get_target(SERVO_PITCH));

  (void)snprintf(msg, sizeof(msg), "%s YAW=%d.%d PITCH=%d.%d\r\n", prefix,
                 yaw10 / 10, (yaw10 % 10 < 0) ? -(yaw10 % 10) : (yaw10 % 10),
                 pitch10 / 10,
                 (pitch10 % 10 < 0) ? -(pitch10 % 10) : (pitch10 % 10));
  ReplyRaw(msg);
}

static void ReplyStatus(void) {
  char msg[144];
  int yt = AngleToTenths(servo_get_target(SERVO_YAW));
  int ya = AngleToTenths(servo_get_angle(SERVO_YAW));
  int pt = AngleToTenths(servo_get_target(SERVO_PITCH));
  int pa = AngleToTenths(servo_get_angle(SERVO_PITCH));
  const char *owner = (s_gamepad_active != 0U) ? "GIMBAL" : "MOTOR";

  (void)snprintf(msg, sizeof(msg),
                 "STATUS GAMEPAD=%s YAW T=%d.%d A=%d.%d PITCH T=%d.%d A=%d.%d\r\n",
                 owner, yt / 10, (yt % 10 < 0) ? -(yt % 10) : (yt % 10),
                 ya / 10, (ya % 10 < 0) ? -(ya % 10) : (ya % 10),
                 pt / 10, (pt % 10 < 0) ? -(pt % 10) : pt % 10,
                 pa / 10, (pa % 10 < 0) ? -(pa % 10) : pa % 10);
  ReplyRaw(msg);
}

/* ------------------------------------------------------------------------- */
/* Commands                                                                  */
/* ------------------------------------------------------------------------- */

static float ClampAxis(float v, float lo, float hi) {
  if (v < lo) {
    return lo;
  }
  if (v > hi) {
    return hi;
  }
  return v;
}

static void SetYaw(float deg) {
  servo_set_angle(SERVO_YAW, ClampAxis(deg, GIMBAL_YAW_MIN_DEG,
                                       GIMBAL_YAW_MAX_DEG));
}

static void SetPitch(float deg) {
  servo_set_angle(SERVO_PITCH, ClampAxis(deg, GIMBAL_PITCH_MIN_DEG,
                                         GIMBAL_PITCH_MAX_DEG));
}

static void CenterBoth(void) {
  SetYaw(GIMBAL_YAW_CENTER_DEG);
  SetPitch(GIMBAL_PITCH_CENTER_DEG);
  s_prev_valid = 0U;
}

static void ExecuteServoCommand(char *cmd) {
  const char *p = cmd + 2; /* skip "S," */
  int channel = 0;
  float angle = 0.0f;

  if (!ParseIntStrict(&p, &channel)) {
    ReplyRaw("ERR USE S,1,ANGLE (YAW) OR S,2,ANGLE (PITCH) OR S,0,90\r\n");
    return;
  }

  if (channel == 0) {
    /* S,0,90 或 S,0 都表示回中；第二项存在时仍校验其为数字。 */
    p = SkipSpaces(p);
    if (*p == ',') {
      p++;
      if (!ParseFloatStrict(&p, &angle) || (*SkipSpaces(p) != '\0')) {
        ReplyRaw("ERR BAD ANGLE\r\n");
        return;
      }
    } else if (*p != '\0') {
      ReplyRaw("ERR BAD FORMAT\r\n");
      return;
    }
    CenterBoth();
    ReplyTargets("OK CENTER");
    return;
  }

  if ((channel != 1) && (channel != 2)) {
    ReplyRaw("ERR BAD CHANNEL (1=YAW, 2=PITCH, 0=CENTER)\r\n");
    return;
  }

  p = SkipSpaces(p);
  if (*p != ',') {
    ReplyRaw("ERR BAD FORMAT\r\n");
    return;
  }
  p++;
  if (!ParseFloatStrict(&p, &angle) || (*SkipSpaces(p) != '\0')) {
    ReplyRaw("ERR BAD ANGLE\r\n");
    return;
  }

  if (channel == 1) {
    SetYaw(angle);
  } else {
    SetPitch(angle);
  }
  ReplyTargets("OK");
}

static void ExecuteCommand(char *line) {
  char *cmd = TrimInPlace(line);

  if (*cmd == '\0') {
    return;
  }

  if (StringEqualsIgnoreCase(cmd, "?") ||
      StringEqualsIgnoreCase(cmd, "STATUS")) {
    ReplyStatus();
    return;
  }

  if (StringEqualsIgnoreCase(cmd, "HELP")) {
    ReplyRaw("CMDS: S,1,YAW | S,2,PITCH | S,0,90 | CENTER | STATUS | "
             "GIMBAL ON|OFF\r\n");
    return;
  }

  if (StringEqualsIgnoreCase(cmd, "CENTER") ||
      StringEqualsIgnoreCase(cmd, "C")) {
    CenterBoth();
    ReplyTargets("OK CENTER");
    return;
  }

  if (((cmd[0] == 'S') || (cmd[0] == 's')) && (cmd[1] == ',')) {
    ExecuteServoCommand(cmd);
    return;
  }

  if (((cmd[0] == 'G') || (cmd[0] == 'g')) &&
      (strlen(cmd) >= 6U)) {
    char head[7];
    size_t i;
    for (i = 0U; i < 6U; i++) {
      head[i] = UpperAscii(cmd[i]);
    }
    head[6] = '\0';
    if ((strcmp(head, "GIMBAL") == 0) &&
        ((cmd[6] == '\0') || (cmd[6] == ' ') || (cmd[6] == '\t'))) {
      char *arg = TrimInPlace(cmd + 6);
      if ((*arg == '\0') || StringEqualsIgnoreCase(arg, "STATUS")) {
        ReplyRaw((s_gamepad_active != 0U)
                     ? "GIMBAL GAMEPAD=GIMBAL (motor stopped)\r\n"
                     : "GIMBAL GAMEPAD=MOTOR\r\n");
      } else if (StringEqualsIgnoreCase(arg, "ON")) {
        if (s_gamepad_active == 0U) {
          s_gamepad_active = 1U;
          s_prev_valid = 0U;
          s_prev_buttons = 0U;
        }
        ReplyRaw("OK GAMEPAD=GIMBAL (motor stopped)\r\n");
      } else if (StringEqualsIgnoreCase(arg, "OFF")) {
        s_gamepad_active = 0U;
        s_prev_valid = 0U;
        s_prev_buttons = 0U;
        ReplyRaw("OK GAMEPAD=MOTOR\r\n");
      } else {
        ReplyRaw("ERR USE GIMBAL ON OR GIMBAL OFF\r\n");
      }
      return;
    }
  }

  ReplyRaw("ERR UNKNOWN CMD (send HELP)\r\n");
}

static void FlushLine(void) {
  if (s_line_overflow != 0U) {
    s_line_overflow = 0U;
    s_line_len = 0U;
    ReplyRaw("ERR LINE TOO LONG\r\n");
    return;
  }
  if (s_line_len == 0U) {
    return;
  }
  s_line[s_line_len] = '\0';
  s_line_len = 0U;
  ExecuteCommand(s_line);
}

/* ------------------------------------------------------------------------- */
/* Public API                                                                */
/* ------------------------------------------------------------------------- */

void Gimbal_Init(gimbal_reply_fn reply) {
  s_reply = reply;
  s_line[0] = '\0';
  s_line_len = 0U;
  s_line_overflow = 0U;
  s_gamepad_active = 0U;
  s_prev_buttons = 0U;
  s_prev_valid = 0U;
}

void Gimbal_OnTerminalData(const uint8_t *data, uint8_t len) {
  uint8_t i;

  if ((data == NULL) || (len == 0U)) {
    return;
  }

  for (i = 0U; i < len; i++) {
    uint8_t b = data[i];
    if ((b == '\r') || (b == '\n') || (b == '\0')) {
      FlushLine();
    } else if ((b == '\b') || (b == 0x7FU)) {
      if (s_line_len > 0U) {
        s_line_len--;
      }
    } else if ((b >= 0x20U) && (b <= 0x7EU)) {
      if (s_line_overflow != 0U) {
        continue;
      }
      if ((uint16_t)s_line_len + 1U < GIMBAL_LINE_MAX) {
        s_line[s_line_len++] = (char)b;
      } else {
        s_line_overflow = 1U;
        s_line_len = 0U;
      }
    } else {
      /* Ignore other control bytes. */
    }
  }

  /* Dabble App 的终端一次「发送」通常是一帧，不一定附带换行。 */
  if (s_line_overflow != 0U) {
    FlushLine();
  } else if (s_line_len > 0U) {
    FlushLine();
  }
}

uint8_t Gimbal_GamepadActive(void) {
  return s_gamepad_active;
}

void Gimbal_SetGamepadActive(uint8_t active) {
  s_gamepad_active = (active != 0U) ? 1U : 0U;
  s_prev_valid = 0U;
  s_prev_buttons = 0U;
}

void Gimbal_HandleGamepad(const gimbal_pad_t *pad) {
  if ((pad == NULL) || (s_gamepad_active == 0U)) {
    return;
  }

  if (pad->mode == GIMBAL_PAD_ANALOG) {
    float radius = (float)(pad->radius & 0x07U);
    float rad = (float)pad->angle * (GIMBAL_PI_F / 180.0f);
    float nx = (radius / GIMBAL_JOY_RADIUS_MAX) * cosf(rad);
    float ny = (radius / GIMBAL_JOY_RADIUS_MAX) * sinf(rad);
    float yaw;
    float pitch;

    if (GIMBAL_YAW_INVERT != 0) {
      nx = -nx;
    }
    if (GIMBAL_PITCH_INVERT != 0) {
      ny = -ny;
    }

    yaw = (nx >= 0.0f)
              ? (GIMBAL_YAW_CENTER_DEG +
                 nx * (GIMBAL_YAW_MAX_DEG - GIMBAL_YAW_CENTER_DEG))
              : (GIMBAL_YAW_CENTER_DEG +
                 nx * (GIMBAL_YAW_CENTER_DEG - GIMBAL_YAW_MIN_DEG));
    pitch = (ny >= 0.0f)
                ? (GIMBAL_PITCH_CENTER_DEG +
                   ny * (GIMBAL_PITCH_MAX_DEG - GIMBAL_PITCH_CENTER_DEG))
                : (GIMBAL_PITCH_CENTER_DEG +
                   ny * (GIMBAL_PITCH_CENTER_DEG - GIMBAL_PITCH_MIN_DEG));

    SetYaw(yaw);
    SetPitch(pitch);
    s_prev_valid = 0U; /* 切回数字模式时首帧按上升沿处理 */
    return;
  }

  /* 数字模式：每次按键按下只步进一次。 */
  {
    uint16_t prev = (s_prev_valid != 0U) ? s_prev_buttons : 0U;
    uint16_t pressed = (uint16_t)(pad->buttons & (uint16_t)(~prev));
    float step = GIMBAL_BUTTON_STEP_DEG;
    float yaw = servo_get_target(SERVO_YAW);
    float pitch = servo_get_target(SERVO_PITCH);
    uint8_t changed = 0U;

    s_prev_buttons = pad->buttons;
    s_prev_valid = 1U;

    if ((pressed & (GIMBAL_BTN_START | GIMBAL_BTN_CROSS)) != 0U) {
      CenterBoth();
      return;
    }

    if ((pressed & GIMBAL_BTN_UP) != 0U) {
      pitch += (GIMBAL_PITCH_INVERT != 0) ? -step : step;
      changed = 1U;
    }
    if ((pressed & GIMBAL_BTN_DOWN) != 0U) {
      pitch += (GIMBAL_PITCH_INVERT != 0) ? step : -step;
      changed = 1U;
    }
    if ((pressed & GIMBAL_BTN_RIGHT) != 0U) {
      yaw += (GIMBAL_YAW_INVERT != 0) ? -step : step;
      changed = 1U;
    }
    if ((pressed & GIMBAL_BTN_LEFT) != 0U) {
      yaw += (GIMBAL_YAW_INVERT != 0) ? step : -step;
      changed = 1U;
    }

    if (changed != 0U) {
      SetYaw(yaw);
      SetPitch(pitch);
    }
  }
}
