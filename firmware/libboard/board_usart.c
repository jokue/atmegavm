#include "board_usart.h"

#include <avr/io.h>

void board_usart_putc(char c) {
    UDR = (uint8_t)c;
}

void board_usart_puts(const char *s) {
    if (s == 0) {
        return;
    }
    while (*s != '\0') {
        board_usart_putc(*s++);
    }
}

void board_usart_put_u16(uint16_t value) {
    char buf[6];
    uint8_t len = 0;
    if (value == 0u) {
        board_usart_putc('0');
        return;
    }
    while (value > 0u && len < sizeof(buf)) {
        buf[len++] = (char)('0' + (value % 10u));
        value /= 10u;
    }
    while (len > 0u) {
        board_usart_putc(buf[--len]);
    }
}
