#include "comm.h"

#include <string.h>
#include "fdcan.h"
#include "usart.h"

#define CAN_TEST_ID 0x100U
#define UART_LINE_LEN 128U
#define UART_RX_LEN 64U
#define UART_LOG_LEN 256U

static uint32_t can_pending;

static char uart_line[UART_LINE_LEN];
static uint32_t uart_line_pos;
static uint32_t uart_line_len;
static uint8_t uart_log[UART_LOG_LEN];
static volatile uint8_t uart_rx_buf[UART_RX_LEN];
static volatile uint32_t uart_rx_head;
static volatile uint32_t uart_rx_tail;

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
    uint32_t next = (uart_rx_head + 1U) % UART_RX_LEN;
    if (next != uart_rx_tail)
    {
      uart_rx_buf[uart_rx_head] = byte;
      uart_rx_head = next;
    }
  }
}

void Comm_Init(void)
{
  SET_BIT(USART2->CR1, USART_CR1_RXNEIE_RXFNEIE);
  HAL_NVIC_SetPriority(USART2_LPUART2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USART2_LPUART2_IRQn);
}

/* 相手が居なければ LEC は ACK エラー（3）になり，MCP2562 と CAN_P・CAN_N までは通っている．
   ビットエラー（4，5）なら TXD から RXD への折り返しが無い */
void Can_Send(uint32_t uptime_ms, CanStats *s)
{
  FDCAN_GlobalTypeDef *can = hfdcan2.Instance;
  if (can_pending)
  {
    if (can->TXBTO & can_pending)
    {
      s->tx_ok++;
    }
    else
    {
      s->tx_fail++;
      HAL_FDCAN_AbortTxRequest(&hfdcan2, can_pending);
    }
    can_pending = 0;
  }

  FDCAN_ProtocolStatusTypeDef ps;
  FDCAN_ErrorCountersTypeDef ec;
  HAL_FDCAN_GetProtocolStatus(&hfdcan2, &ps);
  HAL_FDCAN_GetErrorCounters(&hfdcan2, &ec);
  if (ps.LastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE)
  {
    s->lec = ps.LastErrorCode;
  }
  s->tec = ec.TxErrorCnt;
  s->rec = ec.RxErrorCnt;
  if (ps.BusOff)
  {
    s->bus_off++;
    CLEAR_BIT(can->CCCR, FDCAN_CCCR_INIT);
    return;
  }

  FDCAN_TxHeaderTypeDef h = {
    .Identifier = CAN_TEST_ID,
    .IdType = FDCAN_STANDARD_ID,
    .TxFrameType = FDCAN_DATA_FRAME,
    .DataLength = FDCAN_DLC_BYTES_4,
    .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
    .BitRateSwitch = FDCAN_BRS_OFF,
    .FDFormat = FDCAN_CLASSIC_CAN,
    .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    .MessageMarker = 0,
  };
  uint8_t data[4] = {
    (uint8_t)uptime_ms, (uint8_t)(uptime_ms >> 8), (uint8_t)(uptime_ms >> 16), (uint8_t)(uptime_ms >> 24),
  };
  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &h, data) == HAL_OK)
  {
    can_pending = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan2);
  }
  else
  {
    s->tx_fail++;
  }
}

void Can_Poll(CanStats *s)
{
  FDCAN_RxHeaderTypeDef h;
  uint8_t data[64];
  while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan2, FDCAN_RX_FIFO0) > 0U
         && HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO0, &h, data) == HAL_OK)
  {
    s->rx++;
  }
}

void Uart_Send(const char *line)
{
  if (uart_line_pos < uart_line_len)
  {
    return;
  }
  uart_line_len = (uint32_t)strnlen(line, UART_LINE_LEN);
  memcpy(uart_line, line, uart_line_len);
  uart_line_pos = 0;
}

/* TX と RX を短絡すると，送った順に同じバイトが返り echo が rx と同じだけ増える */
void Uart_Poll(UartStats *s)
{
  if (uart_line_pos < uart_line_len && (USART2->ISR & USART_ISR_TXE_TXFNF))
  {
    uint8_t byte = (uint8_t)uart_line[uart_line_pos++];
    USART2->TDR = byte;
    uart_log[s->tx % UART_LOG_LEN] = byte;
    s->tx++;
  }
  while (uart_rx_tail != uart_rx_head)
  {
    uint8_t byte = uart_rx_buf[uart_rx_tail];
    uart_rx_tail = (uart_rx_tail + 1U) % UART_RX_LEN;
    if (s->rx < s->tx && byte == uart_log[s->rx % UART_LOG_LEN])
    {
      s->echo++;
    }
    s->rx++;
  }
}
