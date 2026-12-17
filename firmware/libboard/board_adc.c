#include "board_adc.h"

#include <avr/io.h>

int16_t board_adc_read(board_adc_channel_t ch) {
    if ((uint8_t)ch > 7u) {
        return -1;
    }
    /* AVCC reference (REFS0 = 1), right-adjusted (ADLAR = 0), select channel */
    ADMUX = (uint8_t)((1u << REFS0) | ((uint8_t)ch & 0x1Fu));
    /* Enable ADC, start conversion, prescaler /8 */
    ADCSRA = (uint8_t)((1u << ADEN) | (1u << ADSC) | (1u << ADPS1) | (1u << ADPS0));

    while (ADCSRA & (uint8_t)(1u << ADSC)) {
        /* Wait for conversion complete */
    }

    uint8_t lo = ADCL;
    uint8_t hi = ADCH;
    return (int16_t)((uint16_t)lo | ((uint16_t)hi << 8u));
}
