#ifndef DRIVE_H
#define DRIVE_H

#include <stdint.h>
#include "frame.h"

#define DRIVE_WHEELS 3U

typedef struct {
  int32_t percent[DRIVE_WHEELS];
} WheelDuty;

WheelDuty Drive_Duty(CmdVel cmd, int32_t center_to_wheel_mm, int32_t speed_max_mm_s);

#endif
