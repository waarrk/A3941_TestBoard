#include "cmdvel.h"

#include <stdbool.h>
#include <stdio.h>
#include "drive.h"
#include "frame.h"
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "velocity.h"

#define WHEEL_CIRCLE_MM 645
/* 車輪の周速の上限．どれかが超えたら全輪を同じ比で縮める．車輪を浮かせてデューティ 100 % で回した
   定常の周速が 9,586〜10,042 mm/s（左後が最も遅い）だったので，3輪とも追従できる値にする．
   フィードバックを使わないときは，この周速をデューティ 100 % とする */
#define WHEEL_SPEED_MAX_MM_S 9500
#define CMD_TIMEOUT_MS 200U
/* 0 にするとエンコーダを見ず，指令をそのままデューティにする */
#define VELOCITY_FEEDBACK 1
/* AMT102-V は 2048 PPR × 4（AMT10 データシート 2024-09-12 版 p.1 注1）で，車輪軸に直結．
   直径 100 mm のホイールの 1カウントの周長 [mm] */
#define WHEEL_MM_PER_COUNT (3.14159265f * 100.0f / 8192.0f)
/* 起動電流で VDS の短絡検出が掛からないよう，デューティを RAMP_STEP_PERMILLE ずつ変える．
   速度のフィードバックも同じ周期で回す */
#define RAMP_STEP_MS 20U
#define RAMP_STEP_PERMILLE 10
#define FAULT_CLEAR_MS 1000U
#define LED_BLINK_MS 500U
#define STATUS_PERIOD_MS 20U
#define RX_BUF_LEN 64U

typedef struct {
  GPIO_TypeDef *phase_port;
  uint16_t phase_pin;
  TIM_HandleTypeDef *htim;
  uint32_t channel;
  int32_t sign;
  TIM_HandleTypeDef *encoder;
  int32_t encoder_sign;
} Motor;

/* 前 θ=0° は J3（CH2，U6），左後 θ=120° は J1（CH1，U1），右後 θ=240° は J7（CH3，U11）．
   CH4 は使わず，デューティ 0 のまま．実機では PHASE High で 3台とも上から見て時計回りに
   回ったので，sign を -1 にする．1輪ずつ回した実測で，前は ENC_3（TIM4），左後は ENC_1（TIM2），
   右後は ENC_2（TIM3）が数え，3輪とも車輪が上から見て反時計回りに転がるとき減ったので，
   encoder_sign を -1 にする */
static const Motor motors[DRIVE_WHEELS] = {
  { PHASE_2_GPIO_Port, PHASE_2_Pin, &htim15, TIM_CHANNEL_2, -1, &htim4, -1 },
  { PHASE_1_GPIO_Port, PHASE_1_Pin, &htim15, TIM_CHANNEL_1, -1, &htim2, -1 },
  { PHASE_3_GPIO_Port, PHASE_3_Pin, &htim16, TIM_CHANNEL_1, -1, &htim3, -1 },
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
static void Motor_Write(const Motor *m, int32_t permille)
{
  uint32_t magnitude = (uint32_t)(permille < 0 ? -permille : permille);
  uint32_t compare = (__HAL_TIM_GET_AUTORELOAD(m->htim) + 1U) * magnitude / 1000U;
  __HAL_TIM_SET_COMPARE(m->htim, m->channel, compare);
  HAL_GPIO_WritePin(m->phase_port, m->phase_pin, permille >= 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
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

/* TIM2 は 32 bit，TIM3・TIM4 は 16 bit のカウンタ．差分を足して int32 の累積にする */
static void Encoder_Update(uint32_t last[MOTOR_COUNT], int32_t position[MOTOR_COUNT])
{
  for (uint32_t i = 0; i < MOTOR_COUNT; i++)
  {
    TIM_HandleTypeDef *t = motors[i].encoder;
    uint32_t now = __HAL_TIM_GET_COUNTER(t);
    uint32_t diff = now - last[i];
    last[i] = now;
    position[i] += (__HAL_TIM_GET_AUTORELOAD(t) == 0xFFFFFFFFU) ? (int32_t)diff : (int32_t)(int16_t)diff;
  }
}

static int32_t step_toward(int32_t current, int32_t target)
{
  if (target - current > RAMP_STEP_PERMILLE)
  {
    return current + RAMP_STEP_PERMILLE;
  }
  if (current - target > RAMP_STEP_PERMILLE)
  {
    return current - RAMP_STEP_PERMILLE;
  }
  return target;
}

/* 前回から進んだカウントで車輪ごとの周速を求め，目標の周速との差で PI 補正したデューティにする */
static void Control(CmdVel cmd, WheelPi *pi, uint32_t dt_ms, const int32_t encoder[MOTOR_COUNT],
                    int32_t encoder_prev[MOTOR_COUNT], const int32_t duty[MOTOR_COUNT],
                    int32_t target[MOTOR_COUNT])
{
#if VELOCITY_FEEDBACK
  float wheel_mm_s[MOTOR_COUNT];
  int32_t applied[MOTOR_COUNT];
  for (uint32_t i = 0; i < MOTOR_COUNT; i++)
  {
    int32_t counts = (int32_t)((uint32_t)encoder[i] - (uint32_t)encoder_prev[i]);
    encoder_prev[i] = encoder[i];
    wheel_mm_s[i] = (float)(motors[i].encoder_sign * counts) * WHEEL_MM_PER_COUNT * 1000.0f / (float)dt_ms;
    applied[i] = motors[i].sign * duty[i];
  }
  WheelSpeed speed = Drive_Speed(cmd, WHEEL_CIRCLE_MM, WHEEL_SPEED_MAX_MM_S);
  WheelDuty wd = WheelPi_Update(pi, speed, wheel_mm_s, applied, RAMP_STEP_PERMILLE, (float)dt_ms / 1000.0f);
#else
  (void)pi; (void)dt_ms; (void)encoder; (void)encoder_prev; (void)duty;
  WheelDuty wd = Drive_Duty(cmd, WHEEL_CIRCLE_MM, WHEEL_SPEED_MAX_MM_S);
#endif
  for (uint32_t i = 0; i < MOTOR_COUNT; i++)
  {
    target[i] = motors[i].sign * wd.permille[i];
  }
}

void CmdVel_Run(void)
{
  int32_t target[MOTOR_COUNT] = {0};
  int32_t duty[MOTOR_COUNT] = {0};
  uint32_t encoder_last[MOTOR_COUNT];
  int32_t encoder[MOTOR_COUNT] = {0};
  int32_t encoder_prev[MOTOR_COUNT] = {0};
  CmdVel cmd = { 0, 0, 0 };
  WheelPi pi = {0};
  for (uint32_t i = 0; i < MOTOR_COUNT; i++)
  {
    Motor_Write(&motors[i], 0);
    encoder_last[i] = __HAL_TIM_GET_COUNTER(motors[i].encoder);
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
  uint32_t control_tick = now;
  uint32_t fault_tick = now;
  uint32_t status_tick = now;

  while (1)
  {
    now = HAL_GetTick();
    Encoder_Update(encoder_last, encoder);
    while (rx_tail != rx_head)
    {
      uint8_t byte = rx_buf[rx_tail];
      rx_tail = (rx_tail + 1U) % RX_BUF_LEN;
      if (Frame_Push(&parser, byte, &cmd))
      {
        cmd_tick = now;
      }
    }

    bool active = now - cmd_tick < CMD_TIMEOUT_MS;
    if (!active)
    {
      cmd = (CmdVel){ 0, 0, 0 };
      WheelPi_Reset(&pi);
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
      Control(cmd, &pi, now - control_tick, encoder, encoder_prev, duty, target);
      control_tick = now;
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

    /* 1行は最長 53 byte で，115200 bit/s で 4.6 ms．受信は割り込みなので送信中も取りこぼさない */
    if (now - status_tick >= STATUS_PERIOD_MS)
    {
      status_tick += STATUS_PERIOD_MS;
      char line[64];
      int len = snprintf(line, sizeof line, "%s %lu %ld %ld %ld\r\n", active ? "OK" : "WAIT",
                         (unsigned long)now, (long)encoder[0], (long)encoder[1], (long)encoder[2]);
      HAL_UART_Transmit(&huart2, (const uint8_t *)line, (uint16_t)len, 10U);
    }

    if (now - fault_tick >= FAULT_CLEAR_MS)
    {
      fault_tick += FAULT_CLEAR_MS;
      Motors_ClearFault();
    }
  }
}
