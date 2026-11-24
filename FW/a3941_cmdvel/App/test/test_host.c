#include <assert.h>
#include <stdio.h>
#include "drive.h"
#include "frame.h"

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
  WheelDuty d = Drive_Duty(cmd, 150, 1000);
  assert(d.percent[0] == w1 && d.percent[1] == w2 && d.percent[2] == w3);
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
  assert_duty((CmdVel){ 0, 500, 0 }, 50, -25, -25);
  assert_duty((CmdVel){ 500, 0, 0 }, 0, -43, 43);
  assert_duty((CmdVel){ 0, 0, 2000 }, 30, 30, 30);
  assert_duty((CmdVel){ 0, 2000, 0 }, 100, -50, -50);

  WheelDuty d = Drive_Duty((CmdVel){ 32767, -32768, 32767 }, 150, 1000);
  for (uint32_t i = 0; i < DRIVE_WHEELS; i++)
  {
    assert(d.percent[i] >= -100 && d.percent[i] <= 100);
  }
}

int main(void)
{
  test_frame();
  test_drive();
  puts("ok");
  return 0;
}
