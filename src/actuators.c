#include "actuators.h"
#include "config.h"
#include <avr/io.h>

void init_led(void)
{
    // Configure PB5 as output for White LED
    DDRB |= (1 << LED);
}

void led_on(void)
{
    PORTB |= (1 << LED);
}

void led_off(void)
{
    PORTB &= ~(1 << LED);
}

void init_servo(void)
{
    // Initialize servo pin as output
    DDRB |= (1 << SERVO);
    // Initialize servo to the centre position
    OCR1A = SERVO_CENTRE_COUNTS;
}

void init_timer1(void)
{
    // Configure Timer1 for Fast PWM mode, non-inverting on OC1A
    TCCR1A |= (1 << WGM11) | (1 << COM1A1);
    // Prescaler 8 with 16MHz clock = 2MHz (40,000 ticks for 50Hz / 20ms)
    ICR1 = PWM_PERIOD_COUNTS - 1;
    TCCR1B |= (1 << WGM13) | (1 << WGM12) | (1 << CS11);
}

void servo_set_position(uint16_t counts)
{
    OCR1A = counts;
}