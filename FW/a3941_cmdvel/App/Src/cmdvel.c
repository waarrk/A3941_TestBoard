#include "cmdvel.h"

#include <stdbool.h>
#include "drive.h"
#include "frame.h"
#include "main.h"
#include "tim.h"

#define CENTER_TO_WHEEL_MM 150
/* デューティ 100 % の車輪の周速 */
#define WHEEL_SPEED_MAX_MM_S 1000
#define CMD_TIMEOUT_MS 200U
/* 起動電流で VDS の短絡検出が掛からないよう，デューティを 1 % ずつ変える */
#define RAMP_STEP_MS 20U
#define FAULT_CLEAR_MS 1000U
#define LED_BLINK_MS 500U
#define RX_BUF_LEN 64U

typedef struct {
  GPIO_TypeDef *phase_port;
  uint16_t phase_pin;
  TIM_HandleTypeDef *htim;
  uint32_t channel;
  int32_t sign;
} Motor;

/* 車輪 1〜3 を M1〜M3 で駆動する．M4 は使わず，デューティ 0 のまま */
static const Motor motors[DRIVE_WHEELS] = {
  { PHASE_1_GPIO_Port, PHASE_1_Pin, &htim15, TIM_CHANNEL_1, 1 },
  { PHASE_2_GPIO_Port, PHASE_2_Pin, &htim15, TIM_CHANNEL_2, 1 },
  { PHASE_3_GPIO_Port, PHASE_3_Pin, &htim16, TIM_CHANNEL_1, 1 },
};
#define MOTOR_COUNT DRIVE_WHEELS

static volatile uint8_t rx_buf[RX_BUF_LEN];
static volatile uint32_t rx_head;
static volatile uint32_t rx_tail;

void USART2_LPUART2_IRQHandler(void)
{
  uint32_t isr = USART2->ISR;
  if (isr & USART_ISR_ORE)
  {
    USART2->ICR = USART_ICR_ORECF;
  }
  if (isr & USART_ISR_RXNE_RXFNE)
  {
    uint8_t byte = (uint8_t)USART2->RDR;
    uint32_t next = (rx_head + 1U) % RX_BUF_LEN;
    if (next != rx_tail)
    {
      rx_buf[rx_head] = byte;
      rx_head = next;
    }
  }
}

/* A3941 は PWMH が High 固定．PWML のデューティで駆動し，PWML Low で同期整流の
   スローディケイ（ブレーキ）になる．PHASE High を正転とする */
static void Motor_Write(const Motor *m, int32_t percent)
{
  uint32_t magnitude = (uint32_t)(percent < 0 ? -percent : percent);
  uint32_t compare = (__HAL_TIM_GET_AUTORELOAD(m->htim) + 1U) * magnitude / 100U;
  __HAL_TIM_SET_COMPARE(m->htim, m->channel, compare);
  HAL_GPIO_WritePin(m->phase_port, m->phase_pin, percent >= 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* RESET を tRES（0.1〜3.5 µs，データシート p.5）より短く Low にすると，V5 を止めずに
   ラッチした故障だけが解除される．NOP 32個で 0.5〜1.5 µs．割り込みで延びると V5 が
   止まるので禁止する．RESET_1〜3 は同じポートにある */
static void Motors_ClearFault(void)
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

static int32_t step_toward(int32_t current, int32_t target)
{
  if (current < target)
  {
    return current + 1;
  }
  if (current > target)
  {
    return current - 1;
  }
  return current;
}

void CmdVel_Run(void)
{
  int32_t target[MOTOR_COUNT] = {0};
  int32_t duty[MOTOR_COUNT] = {0};
  for (uint32_t i = 0; i < MOTOR_COUNT; i++)
  {
    Motor_Write(&motors[i], 0);
  }
  /* RESET Low は V5 が止まり ISO7730 の出力側の電源が落ちて RESET を保てないため，常に High にする */
  HAL_GPIO_WritePin(RESET_1_GPIO_Port, RESET_1_Pin | RESET_2_Pin | RESET_3_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(RESET_4_GPIO_Port, RESET_4_Pin, GPIO_PIN_SET);

  SET_BIT(USART2->CR1, USART_CR1_RXNEIE_RXFNEIE);
  HAL_NVIC_SetPriority(USART2_LPUART2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USART2_LPUART2_IRQn);

  FrameParser parser = {0};
  uint32_t now = HAL_GetTick();
  uint32_t cmd_tick = now - CMD_TIMEOUT_MS;
  uint32_t led_tick = now;
  uint32_t ramp_tick = now;
  uint32_t fault_tick = now;

  while (1)
  {
    now = HAL_GetTick();
    while (rx_tail != rx_head)
    {
      uint8_t byte = rx_buf[rx_tail];
      rx_tail = (rx_tail + 1U) % RX_BUF_LEN;
      CmdVel cmd;
      if (Frame_Push(&parser, byte, &cmd))
      {
        WheelDuty wd = Drive_Duty(cmd, CENTER_TO_WHEEL_MM, WHEEL_SPEED_MAX_MM_S);
        for (uint32_t i = 0; i < MOTOR_COUNT; i++)
        {
          target[i] = motors[i].sign * wd.percent[i];
        }
        cmd_tick = now;
      }
    }

    bool active = now - cmd_tick < CMD_TIMEOUT_MS;
    if (!active)
    {
      for (uint32_t i = 0; i < MOTOR_COUNT; i++)
      {
        target[i] = 0;
        duty[i] = 0;
        Motor_Write(&motors[i], 0);
      }
    }
    if (now - ramp_tick >= RAMP_STEP_MS)
    {
      ramp_tick += RAMP_STEP_MS;
      for (uint32_t i = 0; i < MOTOR_COUNT; i++)
      {
        duty[i] = step_toward(duty[i], target[i]);
        Motor_Write(&motors[i], duty[i]);
      }
    }

    if (now - led_tick >= LED_BLINK_MS)
    {
      led_tick += LED_BLINK_MS;
      HAL_GPIO_TogglePin(LED_1_GPIO_Port, LED_1_Pin);
    }
    HAL_GPIO_WritePin(LED_2_GPIO_Port, LED_2_Pin, active ? GPIO_PIN_SET : GPIO_PIN_RESET);

    if (now - fault_tick >= FAULT_CLEAR_MS)
    {
      fault_tick += FAULT_CLEAR_MS;
      Motors_ClearFault();
    }
  }
}
