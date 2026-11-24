#ifndef FRAME_H
#define FRAME_H

#include <stdbool.h>
#include <stdint.h>

#define FRAME_SOF0 0xA5U
#define FRAME_SOF1 0x5AU
#define FRAME_PAYLOAD_LEN 6U
#define FRAME_LEN (2U + FRAME_PAYLOAD_LEN + 1U)

typedef struct {
  int16_t vx_mm_s;
  int16_t vy_mm_s;
  int16_t wz_mrad_s;
} CmdVel;

typedef struct {
  uint8_t buf[FRAME_LEN];
  uint8_t len;
} FrameParser;

uint8_t Frame_Crc8(const uint8_t *data, uint32_t len);
bool Frame_Push(FrameParser *p, uint8_t byte, CmdVel *out);

#endif
