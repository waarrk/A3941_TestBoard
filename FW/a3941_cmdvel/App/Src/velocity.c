#include "velocity.h"

/* 周速の差 [mm/s] に掛けるゲイン．単位は ‰/(mm/s) と ‰/(mm/s)/s */
#define KP_PERMILLE 0.05f
#define KI_PERMILLE_PER_S 1.0f
#define DUTY_MAX_PERMILLE 1000.0f
/* 車輪を浮かせた実測（2026-12-16）で，定常の周速は 3輪とも 50 ‰ で 292〜314 mm/s，100 ‰ で
   860〜868 mm/s だった．周速 ≈ 11.2 mm/s/‰ ×（デューティ − 23 ‰） */
#define DEADBAND_PERMILLE 23.0f
#define MM_S_PER_PERMILLE 11.2f

void WheelPi_Reset(WheelPi *pi)
{
  for (uint32_t i = 0; i < DRIVE_WHEELS; i++)
  {
    pi->integral_permille[i] = 0.0f;
  }
}

static float feedforward(int32_t mm_s)
{
  float magnitude = DEADBAND_PERMILLE + (float)(mm_s < 0 ? -mm_s : mm_s) / MM_S_PER_PERMILLE;
  return mm_s > 0 ? magnitude : mm_s < 0 ? -magnitude : 0.0f;
}

/* 車輪ごとに デューティ = 不感帯を含むフィードフォワード + KP·差 + 積分．モータの個体差は差と積分が
   吸収し，3輪が目標の周速で回る．デューティが上限を超える周期と，ランプで出しているデューティが
   追いついていない周期は積分を進めない．目標が全輪 0 なら積分を捨てて 0 を返し，ブレーキに任せる */
WheelDuty WheelPi_Update(WheelPi *pi, WheelSpeed target, const float measured_mm_s[DRIVE_WHEELS],
                         const int32_t applied_permille[DRIVE_WHEELS], int32_t ramp_step_permille,
                         float dt_s)
{
  WheelDuty d;
  bool stop = true;
  for (uint32_t i = 0; i < DRIVE_WHEELS; i++)
  {
    stop = stop && target.mm_s[i] == 0;
  }
  if (stop)
  {
    WheelPi_Reset(pi);
  }
  for (uint32_t i = 0; i < DRIVE_WHEELS; i++)
  {
    if (stop)
    {
      d.permille[i] = 0;
      continue;
    }
    float error = (float)target.mm_s[i] - measured_mm_s[i];
    float integral = pi->integral_permille[i] + KI_PERMILLE_PER_S * error * dt_s;
    float duty = feedforward(target.mm_s[i]) + KP_PERMILLE * error + integral;
    float lag = duty - (float)applied_permille[i];
    if (duty <= DUTY_MAX_PERMILLE && duty >= -DUTY_MAX_PERMILLE
        && lag <= (float)ramp_step_permille && lag >= -(float)ramp_step_permille)
    {
      pi->integral_permille[i] = integral;
    }
    duty = duty > DUTY_MAX_PERMILLE ? DUTY_MAX_PERMILLE : duty < -DUTY_MAX_PERMILLE ? -DUTY_MAX_PERMILLE : duty;
    d.permille[i] = (int32_t)(duty < 0.0f ? duty - 0.5f : duty + 0.5f);
  }
  return d;
}
