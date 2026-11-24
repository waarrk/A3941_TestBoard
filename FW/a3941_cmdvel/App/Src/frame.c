#include "frame.h"

/* CRC-8/SMBUS: 多項式 0x07，初期値 0x00 */
uint8_t Frame_Crc8(const uint8_t *data, uint32_t len)
{
  uint8_t crc = 0U;
  for (uint32_t i = 0; i < len; i++)
  {
    crc ^= data[i];
    for (uint32_t b = 0; b < 8U; b++)
    {
      crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

static int16_t read_i16le(const uint8_t *p)
{
  return (int16_t)(uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

bool Frame_Push(FrameParser *p, uint8_t byte, CmdVel *out)
{
  if (p->len == 0U && byte != FRAME_SOF0)
  {
    return false;
  }
  if (p->len == 1U && byte != FRAME_SOF1)
  {
    p->len = (byte == FRAME_SOF0) ? 1U : 0U;
    return false;
  }
  p->buf[p->len++] = byte;
  if (p->len < FRAME_LEN)
  {
    return false;
  }
  p->len = 0U;
  if (Frame_Crc8(&p->buf[2], FRAME_PAYLOAD_LEN) != p->buf[FRAME_LEN - 1U])
  {
    return false;
  }
  out->vx_mm_s = read_i16le(&p->buf[2]);
  out->vy_mm_s = read_i16le(&p->buf[4]);
  out->wz_mrad_s = read_i16le(&p->buf[6]);
  return true;
}
