#ifndef SELFTEST_H
#define SELFTEST_H

#include <stdint.h>
#include "comm.h"
#include "motor.h"

#define SELFTEST_MAGIC 0x41333934U
#define SELFTEST_VERSION 4U

enum { SELFTEST_SINE, SELFTEST_MANUAL, SELFTEST_STEP };
enum { STEP_FORWARD, STEP_STOP_1, STEP_REVERSE, STEP_STOP_2, STEP_COUNT };

/* tools/stlink.py が ST-LINK 越しに読み書きする．並びを変えたら SELFTEST_VERSION と
   tools/stlink.py の FIELDS を合わせて変える */
typedef struct {
  uint32_t magic;
  uint32_t version;
  uint32_t size;
  uint32_t uptime_ms;
  uint32_t mode;
  int32_t manual_duty[MOTOR_COUNT];
  uint32_t cycle;
  uint32_t step;
  int32_t duty[MOTOR_COUNT];
  int32_t encoder[MOTOR_COUNT];
  uint32_t viout_mv[MOTOR_COUNT];
  uint32_t vdda_mv;
  int32_t temp_c;
  int32_t enc_forward[MOTOR_COUNT];
  int32_t enc_reverse[MOTOR_COUNT];
  uint32_t viout_stop_mv[MOTOR_COUNT];
  uint32_t viout_forward_mv[MOTOR_COUNT];
  uint32_t viout_reverse_mv[MOTOR_COUNT];
  CanStats can;
  UartStats uart;
  uint32_t io_level[2];
  uint32_t io_edges[2];
  uint32_t servo_us;
  uint32_t fault_clears;
} SelfTestStatus;

extern SelfTestStatus selftest_status;

void SelfTest_Run(void);

#endif
