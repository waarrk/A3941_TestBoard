#include "analog.h"

#include "adc.h"

static const uint32_t channels[ANALOG_COUNT] = {
  ADC_CHANNEL_0,
  ADC_CHANNEL_1,
  ADC_CHANNEL_3,
  ADC_CHANNEL_4,
  ADC_CHANNEL_VREFINT,
  ADC_CHANNEL_TEMPSENSOR,
};

static uint32_t next;

static void select_channel(uint32_t index)
{
  ADC_ChannelConfTypeDef c = {
    .Channel = channels[index],
    .Rank = ADC_REGULAR_RANK_1,
    .SamplingTime = ADC_SAMPLINGTIME_COMMON_2,
  };
  if (HAL_ADC_ConfigChannel(&hadc1, &c) != HAL_OK)
  {
    Error_Handler();
  }
}

/* ts_vrefint と ts_temp の最小を満たすよう，全チャネルを common2（160.5 サイクル，5.0 µs）で変換する */
void Analog_Init(void)
{
  select_channel(ANALOG_VREFINT);
  select_channel(ANALOG_TEMP);
  next = 0;
}

uint32_t Analog_Poll(uint32_t *raw)
{
  uint32_t index = next;
  next = (next + 1U) % ANALOG_COUNT;
  select_channel(index);
  if (HAL_ADC_Start(&hadc1) != HAL_OK || HAL_ADC_PollForConversion(&hadc1, 1U) != HAL_OK)
  {
    Error_Handler();
  }
  *raw = HAL_ADC_GetValue(&hadc1);
  return index;
}

void Analog_Add(AnalogAcc *acc, uint32_t channel, uint32_t raw)
{
  acc->sum[channel] += raw;
  acc->count[channel]++;
}

uint32_t Analog_Mean(const AnalogAcc *acc, uint32_t channel)
{
  return acc->count[channel] ? acc->sum[channel] / acc->count[channel] : 0U;
}

uint32_t Analog_VddaMv(uint32_t vrefint_raw)
{
  return vrefint_raw ? __HAL_ADC_CALC_VREFANALOG_VOLTAGE(vrefint_raw, ADC_RESOLUTION_12B) : 0U;
}

uint32_t Analog_ToMv(uint32_t vdda_mv, uint32_t raw)
{
  return __HAL_ADC_CALC_DATA_TO_VOLTAGE(vdda_mv, raw, ADC_RESOLUTION_12B);
}

int32_t Analog_TempC(uint32_t vdda_mv, uint32_t raw)
{
  return __HAL_ADC_CALC_TEMPERATURE(vdda_mv, raw, ADC_RESOLUTION_12B);
}
