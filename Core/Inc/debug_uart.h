#ifndef DEBUG_UART_H_
#define DEBUG_UART_H_

#include <stdbool.h>
#include <stdint.h>

bool debug_uart_busy(void);
bool debug_uart_printf(const char *format, ...);
void debug_uart_task(void);
void debug_uart_rx_init(void);
void debug_uart_rx_irq(void);
bool debug_uart_read_line(char *buffer, uint16_t max_len);

#endif /* DEBUG_UART_H_ */
