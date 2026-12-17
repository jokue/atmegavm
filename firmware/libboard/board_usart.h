#ifndef ATMEGAVM_BOARD_USART_H
#define ATMEGAVM_BOARD_USART_H

#include <stdint.h>

void board_usart_putc(char c);
void board_usart_puts(const char *s);
void board_usart_put_u16(uint16_t value);

#endif /* ATMEGAVM_BOARD_USART_H */
