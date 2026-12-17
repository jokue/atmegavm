#ifndef ATMEGAVM_BOARD_ADC_H
#define ATMEGAVM_BOARD_ADC_H

#include <stdint.h>

typedef enum {
    BOARD_ADC_PHOTO = 0, /* PA0: Photosensor */
    BOARD_ADC_POTI  = 1  /* PA1: Potentiometer */
} board_adc_channel_t;

/* Performs a single 10-bit ADC conversion (0..1023), or returns -1 on invalid channel. */
int16_t board_adc_read(board_adc_channel_t ch);

#endif /* ATMEGAVM_BOARD_ADC_H */
