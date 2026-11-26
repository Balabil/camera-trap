#include "timer.h"
#include <avr/io.h>
#include <avr/interrupt.h>

volatile uint16_t millis_ms = 0;
volatile uint16_t hold_started_at_ms = 0;
volatile uint8_t holding = 0;

void init_timer0(void)
{
    // Configure timer0 for CTC mode with a suitable prescaler
    TCCR0A |= (1 << WGM01);              // Set CTC mode
    TCCR0B |= (1 << CS01) | (1 << CS00); // Set prescaler to 64
    OCR0A = 249;                         // 1ms with 16MHz clock and prescaler 64
    TCNT0 = 0;
}

void init_timer0_interrupt(void)
{
    // Turn on interrupts for Timer0
    TIMSK0 |= (1 << OCIE0A); // Enable Timer0 compare match interrupt
}

uint16_t get_hold_elapsed_ms(void)
{
    // Return the elapsed time since the hold started
    return millis_ms - hold_started_at_ms;
}

ISR(TIMER0_COMPA_vect)
{
    millis_ms++;
}