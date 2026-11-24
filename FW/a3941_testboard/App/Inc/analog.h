#ifndef ANALOG_H
#define ANALOG_H

#include <stdint.h>

enum {
  ANALOG_VIOUT_1,
  ANALOG_VIOUT_2,
  ANALOG_VIOUT_3,
  ANALOG_VIOUT_4,
  ANALOG_VREFINT,
  ANALOG_TEMP,
  ANALOG_COUNT,
};

typedef struct {
  uint32_t sum[ANALOG_COUNT];
  uint32_t count[ANALOG_COUNT];
} AnalogAcc;

void Analog_Init(void);
uint32_t Analog_Poll(uint32_t *raw);
void Analog_Add(AnalogAcc *acc, uint32_t channel, uint32_t raw);
uint32_t Analog_Mean(const AnalogAcc *acc, uint32_t channel);
uint32_t Analog_VddaMv(uint32_t vrefint_raw);
uint32_t Analog_ToMv(uint32_t vdda_mv, uint32_t raw);
int32_t Analog_TempC(uint32_t vdda_mv, uint32_t raw);

#endif
