#ifndef DRIVE_H
#define DRIVE_H

#include <stdint.h>
#include "frame.h"

#define DRIVE_WHEELS 3U

typedef struct {
  int32_t permille[DRIVE_WHEELS];
} WheelDuty;

typedef struct {
  int32_t mm_s[DRIVE_WHEELS];
} WheelSpeed;

WheelSpeed Drive_Speed(CmdVel cmd, int32_t wheel_circle_mm, int32_t speed_max_mm_s);
WheelDuty Drive_Duty(CmdVel cmd, int32_t wheel_circle_mm, int32_t speed_max_mm_s);

#endif
