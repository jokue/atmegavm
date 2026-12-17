#ifndef ATMEGAVM_BOARD_SEG7_H
#define ATMEGAVM_BOARD_SEG7_H

#include <stdint.h>

/* Dual multiplexed 7-segment displays:
 * Segments (active-low on PORTB): A=PB4, B=PB5, C=PB6, D=PB0, E=PB1, F=PB3, G=PB2
 * Digit anodes (active-high on PORTD): left/tens = PD1 (DIS2), right/ones = PD0 (DIS1)
 */
void   board_seg7_init(void);
int8_t board_seg7_set_number(int8_t value); /* Range -9..99 */
void   board_seg7_set_hex(uint8_t value);   /* Range 0x00..0xFF */
void   board_seg7_set_raw(uint8_t left_pattern, uint8_t right_pattern);
void   board_seg7_off(void);

/* Call periodically in your main loop to multiplex the left and right digits. */
void   board_seg7_poll(void);

#endif /* ATMEGAVM_BOARD_SEG7_H */
