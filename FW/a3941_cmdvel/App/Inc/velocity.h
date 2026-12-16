#ifndef VELOCITY_H
#define VELOCITY_H

#include <stdint.h>
#include "drive.h"

typedef struct {
  float integral_permille[DRIVE_WHEELS];
} WheelPi;

void WheelPi_Reset(WheelPi *pi);
WheelDuty WheelPi_Update(WheelPi *pi, WheelSpeed target, const float measured_mm_s[DRIVE_WHEELS],
                         const int32_t applied_permille[DRIVE_WHEELS], int32_t ramp_step_permille,
                         float dt_s);

#endif
