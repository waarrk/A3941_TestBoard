#include "drive.h"

/* 3輪オムニ．車輪 i は機体中心から角度 θi（x 軸の正から反時計回り）の位置にあり，
   反時計回りの接線方向を正とする．周速 = -sinθi·vx + cosθi·vy + R·ωz */
static const int32_t sin_milli[DRIVE_WHEELS] = { 0, 866, -866 };
static const int32_t cos_milli[DRIVE_WHEELS] = { 1000, -500, -500 };

static int32_t abs_i32(int32_t x)
{
  return x < 0 ? -x : x;
}

/* どれかの周速が上限を超えたら，全輪を同じ比で縮めて進行方向と旋回の比を保つ */
WheelDuty Drive_Duty(CmdVel cmd, int32_t center_to_wheel_mm, int32_t speed_max_mm_s)
{
  int32_t speed[DRIVE_WHEELS];
  int32_t peak = 0;
  for (uint32_t i = 0; i < DRIVE_WHEELS; i++)
  {
    speed[i] = (-sin_milli[i] * cmd.vx_mm_s + cos_milli[i] * cmd.vy_mm_s
                + center_to_wheel_mm * cmd.wz_mrad_s) / 1000;
    if (abs_i32(speed[i]) > peak)
    {
      peak = abs_i32(speed[i]);
    }
  }
  WheelDuty d;
  for (uint32_t i = 0; i < DRIVE_WHEELS; i++)
  {
    if (peak > speed_max_mm_s)
    {
      speed[i] = speed[i] * speed_max_mm_s / peak;
    }
    d.percent[i] = speed[i] * 100 / speed_max_mm_s;
  }
  return d;
}
