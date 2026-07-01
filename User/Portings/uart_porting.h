#ifndef UART_PORTING_H
#define UART_PORTING_H

#include <stdint.h>

void uart_porting_init(void);
uint16_t uart_porting_read(uint8_t *buf, uint16_t max_len);
void uart_porting_write(const uint8_t *data, uint16_t len);
int uart_porting_printf(const char *fmt, ...);

#endif  /* UART_PORTING_H */
