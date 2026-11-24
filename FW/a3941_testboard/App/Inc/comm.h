#ifndef COMM_H
#define COMM_H

#include <stdint.h>

typedef struct {
  uint32_t tx_ok;
  uint32_t tx_fail;
  uint32_t lec;
  uint32_t tec;
  uint32_t rec;
  uint32_t rx;
  uint32_t bus_off;
} CanStats;

typedef struct {
  uint32_t tx;
  uint32_t rx;
  uint32_t echo;
} UartStats;

void Comm_Init(void);
void Can_Send(uint32_t uptime_ms, CanStats *s);
void Can_Poll(CanStats *s);
void Uart_Send(const char *line);
void Uart_Poll(UartStats *s);

#endif
