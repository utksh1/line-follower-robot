#include "debug_uart.h"

#include "main.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>

#define huart huart1
extern UART_HandleTypeDef huart;

#define DEBUG_TX_SIZE 160U
#define DEBUG_RX_SIZE 128U
#define DEBUG_RX_LINE_SIZE 64U

static char debug_tx[DEBUG_TX_SIZE];
static uint16_t debug_tx_length = 0U;
static uint16_t debug_tx_index = 0U;

static volatile uint8_t debug_rx[DEBUG_RX_SIZE];
static volatile uint16_t debug_rx_head = 0U;
static volatile uint16_t debug_rx_tail = 0U;
static char rx_line[DEBUG_RX_LINE_SIZE];
static uint16_t rx_line_len = 0U;
static bool rx_overflow = false;

bool debug_uart_busy(void)
{
  return debug_tx_length != 0U;
}

bool debug_uart_printf(const char *format, ...)
{
  if (debug_uart_busy() || (format == NULL)) return false;

  va_list args;
  va_start(args, format);
  int length = vsnprintf(debug_tx, sizeof(debug_tx), format, args);
  va_end(args);

  if (length < 0) return false;

  debug_tx_length = (uint16_t)((length < (int)DEBUG_TX_SIZE) ?
                               length : ((int)DEBUG_TX_SIZE - 1));
  debug_tx_index = 0U;
  return true;
}

void debug_uart_task(void)
{
  if (debug_tx_index < debug_tx_length) {
    if (__HAL_UART_GET_FLAG(&huart, UART_FLAG_TXFNF)) {
      huart.Instance->TDR = (uint8_t)debug_tx[debug_tx_index++];
    }
  } else if ((debug_tx_length != 0U) &&
             __HAL_UART_GET_FLAG(&huart, UART_FLAG_TC)) {
    debug_tx_length = 0U;
    debug_tx_index = 0U;
  }
}

void debug_uart_rx_init(void)
{
  debug_rx_head = 0U;
  debug_rx_tail = 0U;
  rx_line_len = 0U;
  rx_overflow = false;

  __HAL_UART_CLEAR_FLAG(&huart, UART_CLEAR_OREF | UART_CLEAR_FEF |
                                UART_CLEAR_NEF | UART_CLEAR_PEF);
  while (__HAL_UART_GET_FLAG(&huart, UART_FLAG_RXFNE)) {
    (void)huart.Instance->RDR;
  }
  __HAL_UART_ENABLE_IT(&huart, UART_IT_RXNE);
  HAL_NVIC_SetPriority(USART1_IRQn, 2U, 0U);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
}

void debug_uart_rx_irq(void)
{
  __HAL_UART_CLEAR_FLAG(&huart, UART_CLEAR_OREF | UART_CLEAR_FEF |
                                UART_CLEAR_NEF | UART_CLEAR_PEF);

  while (__HAL_UART_GET_FLAG(&huart, UART_FLAG_RXFNE)) {
    uint8_t byte = (uint8_t)(huart.Instance->RDR & 0xFFU);
    uint16_t next = (uint16_t)((debug_rx_head + 1U) % DEBUG_RX_SIZE);
    if (next != debug_rx_tail) {
      debug_rx[debug_rx_head] = byte;
      debug_rx_head = next;
    }
  }
}

bool debug_uart_read_line(char *buffer, uint16_t max_len)
{
  if ((buffer == NULL) || (max_len == 0U)) {
    return false;
  }

  while (debug_rx_tail != debug_rx_head) {
    char ch = (char)debug_rx[debug_rx_tail];
    debug_rx_tail = (uint16_t)((debug_rx_tail + 1U) % DEBUG_RX_SIZE);

    if ((ch == '\r') || (ch == '\n')) {
      if (rx_overflow) {
        rx_overflow = false;
        rx_line_len = 0U;
        continue;
      }
      if (rx_line_len > 0U) {
        uint16_t copy_len = (rx_line_len < (uint16_t)(max_len - 1U)) ?
                            rx_line_len : (uint16_t)(max_len - 1U);
        for (uint16_t i = 0U; i < copy_len; i++) {
          buffer[i] = rx_line[i];
        }
        buffer[copy_len] = '\0';
        rx_line_len = 0U;
        return true;
      }
      continue;
    }

    if (!rx_overflow) {
      if (rx_line_len < (uint16_t)(DEBUG_RX_LINE_SIZE - 1U)) {
        rx_line[rx_line_len++] = ch;
      } else {
        rx_overflow = true;
      }
    }
  }

  return false;
}
