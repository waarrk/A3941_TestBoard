#include "selftest.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include "analog.h"
#include "main.h"
#include "tim.h"

#define TEST_DUTY_PERCENT 50
/* 起動電流で VDS の短絡検出が掛からないよう，デューティを 1 % ずつ変える */
#define RAMP_STEP_MS 20U
#define FAULT_CLEAR_MS 1000U
#define LED_BLINK_MS 500U
#define LIVE_MS 100U
#define CAN_PERIOD_MS 100U
#define UART_PERIOD_MS 1000U
/* SERVO_PWM は TIM14 の 1 µs 刻み．1000〜2000 µs を 4 s で往復する */
#define SERVO_MIN_US 1000U
#define SERVO_PERIOD_MS 4000U
/* サインは振幅 50 %，周期 8 s．傾きの最大は 39 %/s で，1 % / 20 ms の制限より緩い */
#define SINE_PERIOD_MS 8000U

typedef struct {
  int32_t sign;
  uint32_t duration_ms;
  uint32_t settle_ms;
} Step;

/* 正転・逆転は 50 % までの加速 1 s の後に 1.5 s 測る．停止は減速 1 s の後に 1 s 測る */
static const Step steps[STEP_COUNT] = {
  [STEP_FORWARD] = { 1, 3000U, 1500U },
  [STEP_STOP_1] = { 0, 2000U, 1000U },
  [STEP_REVERSE] = { -1, 3000U, 1500U },
  [STEP_STOP_2] = { 0, 2000U, 1000U },
};

__attribute__((used)) SelfTestStatus selftest_status;

typedef struct {
  uint32_t tick;
  bool measuring;
  int32_t encoder_start[MOTOR_COUNT];
  AnalogAcc acc;
} StepState;

static uint32_t host_u32(const uint32_t *p)
{
  return *(const volatile uint32_t *)p;
}

static int32_t host_i32(const int32_t *p)
{
  return *(const volatile int32_t *)p;
}

static int32_t clamp_duty(int32_t x)
{
  return x > 100 ? 100 : (x < -100 ? -100 : x);
}

static void step_begin(StepState *st, uint32_t now)
{
  st->tick = now;
  st->measuring = false;
}

static void record(SelfTestStatus *s, const StepState *st, uint32_t i)
{
  int32_t delta = s->encoder[i] - st->encoder_start[i];
  uint32_t viout = Analog_ToMv(s->vdda_mv, Analog_Mean(&st->acc, ANALOG_VIOUT_1 + i));
  switch (s->step)
  {
    case STEP_FORWARD:
      s->enc_forward[i] = delta;
      s->viout_forward_mv[i] = viout;
      break;
    case STEP_REVERSE:
      s->enc_reverse[i] = delta;
      s->viout_reverse_mv[i] = viout;
      break;
    default:
      s->viout_stop_mv[i] = viout;
      break;
  }
}

static void step_finish(SelfTestStatus *s, const StepState *st)
{
  for (uint32_t i = 0; i < MOTOR_COUNT; i++)
  {
    record(s, st, i);
  }
}

static void step_advance(SelfTestStatus *s)
{
  s->step = (s->step + 1U) % STEP_COUNT;
  if (s->step == STEP_FORWARD)
  {
    s->cycle++;
  }
}

static void auto_restart(SelfTestStatus *s, StepState *st, uint32_t now)
{
  s->cycle = 0;
  s->step = STEP_FORWARD;
  for (uint32_t i = 0; i < MOTOR_COUNT; i++)
  {
    s->enc_forward[i] = 0;
    s->enc_reverse[i] = 0;
    s->viout_stop_mv[i] = 0;
    s->viout_forward_mv[i] = 0;
    s->viout_reverse_mv[i] = 0;
  }
  step_begin(st, now);
}

static void measure_begin(const SelfTestStatus *s, StepState *st)
{
  st->measuring = true;
  st->acc = (AnalogAcc){0};
  for (uint32_t i = 0; i < MOTOR_COUNT; i++)
  {
    st->encoder_start[i] = s->encoder[i];
  }
}

/* 全モータを同時に回す．正の半周期を正転，負の半周期を逆転として測る */
static void update_sine(SelfTestStatus *s, StepState *st, uint32_t now, int32_t target[MOTOR_COUNT])
{
  uint32_t phase = (now - st->tick) % SINE_PERIOD_MS;
  uint32_t half = phase < SINE_PERIOD_MS / 2U ? STEP_FORWARD : STEP_REVERSE;
  if (!st->measuring)
  {
    measure_begin(s, st);
  }
  if (half != s->step)
  {
    step_finish(s, st);
    s->step = half;
    if (half == STEP_FORWARD)
    {
      s->cycle++;
    }
    measure_begin(s, st);
  }
  int32_t duty = (int32_t)lroundf(TEST_DUTY_PERCENT * sinf(2.0f * (float)M_PI * (float)phase / (float)SINE_PERIOD_MS));
  for (uint32_t i = 0; i < MOTOR_COUNT; i++)
  {
    target[i] = duty;
  }
}

static void update_step(SelfTestStatus *s, StepState *st, uint32_t now, int32_t target[MOTOR_COUNT])
{
  const Step *step = &steps[s->step];
  uint32_t elapsed = now - st->tick;
  if (!st->measuring && elapsed >= step->settle_ms)
  {
    measure_begin(s, st);
  }
  if (elapsed >= step->duration_ms)
  {
    step_finish(s, st);
    step_advance(s);
    step_begin(st, now);
  }
  for (uint32_t i = 0; i < MOTOR_COUNT; i++)
  {
    target[i] = steps[s->step].sign * TEST_DUTY_PERCENT;
  }
}

static int32_t step_toward(int32_t current, int32_t target)
{
  return current < target ? current + 1 : (current > target ? current - 1 : current);
}

static uint32_t servo_us(uint32_t now)
{
  uint32_t half = SERVO_PERIOD_MS / 2U;
  uint32_t phase = now % SERVO_PERIOD_MS;
  return SERVO_MIN_US + (phase < half ? phase : SERVO_PERIOD_MS - phase) * 1000U / half;
}

static void update_io(SelfTestStatus *s)
{
  static GPIO_TypeDef *const ports[2] = { IO_1_GPIO_Port, IO_2_GPIO_Port };
  static const uint16_t pins[2] = { IO_1_Pin, IO_2_Pin };
  for (uint32_t i = 0; i < 2U; i++)
  {
    uint32_t level = HAL_GPIO_ReadPin(ports[i], pins[i]) == GPIO_PIN_SET;
    if (level != s->io_level[i])
    {
      s->io_edges[i]++;
      s->io_level[i] = level;
    }
  }
}

static void send_uart_line(const SelfTestStatus *s)
{
  char line[128];
  snprintf(line, sizeof line, "t=%lu s=%lu d=%ld,%ld,%ld,%ld e=%ld,%ld,%ld,%ld\r\n",
           (unsigned long)(s->uptime_ms / 1000U), (unsigned long)s->step,
           (long)s->duty[0], (long)s->duty[1], (long)s->duty[2], (long)s->duty[3],
           (long)s->encoder[0], (long)s->encoder[1], (long)s->encoder[2], (long)s->encoder[3]);
  Uart_Send(line);
}

void SelfTest_Run(void)
{
  SelfTestStatus *s = &selftest_status;
  s->magic = SELFTEST_MAGIC;
  s->version = SELFTEST_VERSION;
  s->size = sizeof *s;

  Motor_Init();
  Analog_Init();
  Comm_Init();
  HAL_GPIO_WritePin(LED_1_GPIO_Port, LED_1_Pin, GPIO_PIN_SET);

  uint32_t now = HAL_GetTick();
  uint32_t ramp_tick = now;
  uint32_t fault_tick = now;
  uint32_t led_tick = now;
  uint32_t live_tick = now;
  uint32_t can_tick = now;
  uint32_t uart_tick = now;
  uint32_t mode = SELFTEST_SINE;
  int32_t target[MOTOR_COUNT] = {0};
  StepState st;
  AnalogAcc live = {0};
  auto_restart(s, &st, now);

  while (1)
  {
    now = HAL_GetTick();
    s->uptime_ms = now;
    Encoder_Update(s->encoder);

    uint32_t raw;
    uint32_t ch = Analog_Poll(&raw);
    Analog_Add(&live, ch, raw);
    if (st.measuring)
    {
      Analog_Add(&st.acc, ch, raw);
    }
    if (now - live_tick >= LIVE_MS)
    {
      live_tick += LIVE_MS;
      s->vdda_mv = Analog_VddaMv(Analog_Mean(&live, ANALOG_VREFINT));
      s->temp_c = Analog_TempC(s->vdda_mv, Analog_Mean(&live, ANALOG_TEMP));
      for (uint32_t i = 0; i < MOTOR_COUNT; i++)
      {
        s->viout_mv[i] = Analog_ToMv(s->vdda_mv, Analog_Mean(&live, ANALOG_VIOUT_1 + i));
      }
      live = (AnalogAcc){0};
    }

    uint32_t requested = host_u32(&s->mode);
    if (requested != mode)
    {
      mode = requested;
      auto_restart(s, &st, now);
    }
    if (mode == SELFTEST_MANUAL)
    {
      for (uint32_t i = 0; i < MOTOR_COUNT; i++)
      {
        target[i] = clamp_duty(host_i32(&s->manual_duty[i]));
      }
    }
    else if (mode == SELFTEST_SINE)
    {
      update_sine(s, &st, now, target);
    }
    else
    {
      update_step(s, &st, now, target);
    }
    if (now - ramp_tick >= RAMP_STEP_MS)
    {
      ramp_tick += RAMP_STEP_MS;
      for (uint32_t i = 0; i < MOTOR_COUNT; i++)
      {
        s->duty[i] = step_toward(s->duty[i], target[i]);
        Motor_Write(i, s->duty[i]);
      }
      s->servo_us = servo_us(now);
      __HAL_TIM_SET_COMPARE(&htim14, TIM_CHANNEL_1, s->servo_us);
    }

    if (now - can_tick >= CAN_PERIOD_MS)
    {
      can_tick += CAN_PERIOD_MS;
      Can_Send(now, &s->can);
    }
    Can_Poll(&s->can);
    if (now - uart_tick >= UART_PERIOD_MS)
    {
      uart_tick += UART_PERIOD_MS;
      send_uart_line(s);
    }
    Uart_Poll(&s->uart);
    update_io(s);

    if (now - led_tick >= LED_BLINK_MS)
    {
      led_tick += LED_BLINK_MS;
      HAL_GPIO_TogglePin(LED_1_GPIO_Port, LED_1_Pin);
      HAL_GPIO_TogglePin(LED_2_GPIO_Port, LED_2_Pin);
    }
    if (now - fault_tick >= FAULT_CLEAR_MS)
    {
      fault_tick += FAULT_CLEAR_MS;
      Motor_ClearFault();
      s->fault_clears++;
    }
  }
}
