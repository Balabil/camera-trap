#ifndef TIMER_H
#define TIMER_H

#include <stdint.h>

extern volatile uint16_t millis_ms;
extern volatile uint16_t hold_started_at_ms;
extern volatile uint8_t holding;

void init_timer0(void);
void init_timer0_interrupt(void);
uint16_t get_hold_elapsed_ms(void);

#endif // TIMER_H