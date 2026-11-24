#include "motor.h"

#include "main.h"
#include "tim.h"

typedef struct {
  GPIO_TypeDef *phase_port;
  uint16_t phase_pin;
  TIM_HandleTypeDef *pwm;
  uint32_t channel;
  TIM_HandleTypeDef *encoder;
} Motor;

static const Motor motors[MOTOR_COUNT] = {
  { PHASE_1_GPIO_Port, PHASE_1_Pin, &htim15, TIM_CHANNEL_1, &htim2 },
  { PHASE_2_GPIO_Port, PHASE_2_Pin, &htim15, TIM_CHANNEL_2, &htim3 },
  { PHASE_3_GPIO_Port, PHASE_3_Pin, &htim16, TIM_CHANNEL_1, &htim4 },
  { PHASE_4_GPIO_Port, PHASE_4_Pin, &htim17, TIM_CHANNEL_1, &htim1 },
};

static uint32_t encoder_last[MOTOR_COUNT];

/* RESET Low は V5 が止まり ISO7730 の出力側の電源が落ちて RESET を保てないため，常に High にする */
void Motor_Init(void)
{
  for (uint32_t i = 0; i < MOTOR_COUNT; i++)
  {
    Motor_Write(i, 0);
    encoder_last[i] = __HAL_TIM_GET_COUNTER(motors[i].encoder);
  }
  HAL_GPIO_WritePin(RESET_1_GPIO_Port, RESET_1_Pin | RESET_2_Pin | RESET_3_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(RESET_4_GPIO_Port, RESET_4_Pin, GPIO_PIN_SET);
}

/* A3941 は PWMH が High 固定．PWML のデューティで駆動し，PWML Low で同期整流の
   スローディケイ（ブレーキ）になる．PHASE High を正転とする */
void Motor_Write(uint32_t index, int32_t percent)
{
  const Motor *m = &motors[index];
  uint32_t magnitude = (uint32_t)(percent < 0 ? -percent : percent);
  __HAL_TIM_SET_COMPARE(m->pwm, m->channel, (__HAL_TIM_GET_AUTORELOAD(m->pwm) + 1U) * magnitude / 100U);
  HAL_GPIO_WritePin(m->phase_port, m->phase_pin, percent >= 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* RESET を tRES（0.1〜3.5 µs，データシート p.5）より短く Low にすると，V5 を止めずに
   ラッチした故障だけが解除される．NOP 32個で 0.5〜1.5 µs．割り込みで延びると V5 が
   止まるので禁止する．RESET_1〜3 は同じポートにある */
void Motor_ClearFault(void)
{
  const uint32_t c = RESET_1_Pin | RESET_2_Pin | RESET_3_Pin;
  __disable_irq();
  RESET_1_GPIO_Port->BRR = c;
  RESET_4_GPIO_Port->BRR = RESET_4_Pin;
  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
  RESET_1_GPIO_Port->BSRR = c;
  RESET_4_GPIO_Port->BSRR = RESET_4_Pin;
  __enable_irq();
}

/* TIM2 は 32 bit，TIM1・TIM3・TIM4 は 16 bit．差分を符号付きにして積算する */
void Encoder_Update(int32_t position[MOTOR_COUNT])
{
  for (uint32_t i = 0; i < MOTOR_COUNT; i++)
  {
    TIM_HandleTypeDef *t = motors[i].encoder;
    uint32_t now = __HAL_TIM_GET_COUNTER(t);
    uint32_t diff = now - encoder_last[i];
    encoder_last[i] = now;
    position[i] += (__HAL_TIM_GET_AUTORELOAD(t) == 0xFFFFFFFFU) ? (int32_t)diff : (int32_t)(int16_t)diff;
  }
}
