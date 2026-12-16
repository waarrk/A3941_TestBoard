#include <assert.h>
#include <stdio.h>
#include "drive.h"
#include "frame.h"
#include "velocity.h"

static bool push_all(FrameParser *p, const uint8_t *bytes, uint32_t len, CmdVel *out)
{
  bool got = false;
  for (uint32_t i = 0; i < len; i++)
  {
    got = Frame_Push(p, bytes[i], out) || got;
  }
  return got;
}

static void assert_duty(CmdVel cmd, int32_t w1, int32_t w2, int32_t w3)
{
  WheelDuty d = Drive_Duty(cmd, 645, 1000);
  assert(d.permille[0] == w1 && d.permille[1] == w2 && d.permille[2] == w3);
}

/* ROS/a3941_cmd_vel_bridge/test/test_frame.py と同じ値 */
static void test_frame(void)
{
  const uint8_t check[] = "123456789";
  assert(Frame_Crc8(check, 9U) == 0xF4U);

  FrameParser p = {0};
  CmdVel cmd;
  const uint8_t a[] = { 0xA5, 0x5A, 0xF4, 0x01, 0x38, 0xFF, 0x18, 0xFC, 0xCE };
  assert(push_all(&p, a, sizeof a, &cmd));
  assert(cmd.vx_mm_s == 500 && cmd.vy_mm_s == -200 && cmd.wz_mrad_s == -1000);

  const uint8_t noisy[] = { 0x00, 0xA5, 0xA5, 0x5A, 0x06, 0xFF, 0x00, 0x00, 0xD0, 0x07, 0x60 };
  assert(push_all(&p, noisy, sizeof noisy, &cmd));
  assert(cmd.vx_mm_s == -250 && cmd.vy_mm_s == 0 && cmd.wz_mrad_s == 2000);

  const uint8_t bad_crc[] = { 0xA5, 0x5A, 0xFF, 0x7F, 0x00, 0x80, 0xFF, 0x7F, 0xA6 };
  assert(!push_all(&p, bad_crc, sizeof bad_crc, &cmd));
  const uint8_t max[] = { 0xA5, 0x5A, 0xFF, 0x7F, 0x00, 0x80, 0xFF, 0x7F, 0xA7 };
  assert(push_all(&p, max, sizeof max, &cmd));
  assert(cmd.vx_mm_s == 32767 && cmd.vy_mm_s == -32768 && cmd.wz_mrad_s == 32767);
}

static void test_drive(void)
{
  assert_duty((CmdVel){ 0, 500, 0 }, 500, -250, -250);
  assert_duty((CmdVel){ 500, 0, 0 }, 0, -433, 433);
  assert_duty((CmdVel){ 0, 0, 1000 }, 322, 322, 322);
  assert_duty((CmdVel){ 0, 0, 4000 }, 1000, 1000, 1000);
  assert_duty((CmdVel){ 0, 2000, 0 }, 1000, -500, -500);

  WheelDuty d = Drive_Duty((CmdVel){ 32767, -32768, 32767 }, 645, 1000);
  for (uint32_t i = 0; i < DRIVE_WHEELS; i++)
  {
    assert(d.permille[i] >= -1000 && d.permille[i] <= 1000);
  }
}

static bool near(float a, float b, float tol)
{
  return a - b < tol && b - a < tol;
}

/* モータの個体差を，デューティ 1 ‰ あたりの無負荷の周速が車輪ごとに 6・8・11 mm/s と違う
   1次遅れ（時定数 0.3 s，計測は 1周期遅れ）で表す．旋回の指令で 3輪が同じ周速にそろうか */
static void test_wheel_pi_equalizes_motors(void)
{
  const float gain[DRIVE_WHEELS] = { 6.0f, 8.0f, 11.0f };
  WheelPi pi = {0};
  float v[DRIVE_WHEELS] = {0};
  float measured[DRIVE_WHEELS] = {0};
  int32_t applied[DRIVE_WHEELS] = {0};
  WheelSpeed target = Drive_Speed((CmdVel){ 0, 0, 1000 }, 645, 8000);
  for (uint32_t k = 0; k < 500U; k++)
  {
    WheelDuty d = WheelPi_Update(&pi, target, measured, applied, 10, 0.02f);
    for (uint32_t i = 0; i < DRIVE_WHEELS; i++)
    {
      applied[i] = d.permille[i];
      measured[i] = v[i];
      v[i] += (gain[i] * (float)d.permille[i] - v[i]) * 0.02f / 0.3f;
    }
  }
  /* デューティは 1 ‰ 刻みなので，周速は gain mm/s 刻みでしか合わない */
  for (uint32_t i = 0; i < DRIVE_WHEELS; i++)
  {
    assert(target.mm_s[i] == 322);
    assert(near(v[i], 322.0f, gain[i]));
  }
}

static void test_wheel_pi_stop_and_limit(void)
{
  WheelPi pi = {0};
  const float still[DRIVE_WHEELS] = {0};
  WheelDuty d = {{0}};
  for (uint32_t k = 0; k < 1000U; k++)
  {
    d = WheelPi_Update(&pi, (WheelSpeed){{ 8000, -8000, 4000 }}, still, d.permille, 10, 0.02f);
  }
  assert(d.permille[0] == 1000 && d.permille[1] == -1000 && d.permille[2] == 1000);
  assert(pi.integral_permille[0] <= 1000.0f && pi.integral_permille[1] >= -1000.0f);

  const float moving[DRIVE_WHEELS] = { 500.0f, 500.0f, 500.0f };
  d = WheelPi_Update(&pi, (WheelSpeed){{ 0, 0, 0 }}, moving, d.permille, 10, 0.02f);
  assert(d.permille[0] == 0 && d.permille[1] == 0 && d.permille[2] == 0);
  assert(pi.integral_permille[0] == 0.0f && pi.integral_permille[2] == 0.0f);
}

int main(void)
{
  test_frame();
  test_drive();
  test_wheel_pi_equalizes_motors();
  test_wheel_pi_stop_and_limit();
  puts("ok");
  return 0;
}
