#include "sensors.h"
#include "config.h"
#include <avr/io.h>
#include <avr/interrupt.h>

volatile uint8_t left_pir_live = 0;
volatile uint8_t right_pir_live = 0;
volatile uint16_t light_level = 0;
volatile uint16_t battery_level = 0;

void init_motion_sensors(void)
{
    // Configure PD2 (INT0) and PD3 (INT1) as inputs for PIR sensors
    DDRD &= ~(1 << PIR1);
    DDRD &= ~(1 << PIR2);
}

void init_ldr(void)
{
    // Configure PC0 as input for LDR
    DDRC &= ~(1 << LDR);
}

void init_adc(void)
{
    // Set reference voltage = VCC (5V)
    ADMUX |= (1 << REFS0);
    // Clear MUX3:0 to access ADC0 (PC0)
    ADMUX &= ~((1 << MUX0) | (1 << MUX1) | (1 << MUX2) | (1 << MUX3));
    // Enable ADC + set prescaler to 128 (125kHz)
    ADCSRA |= (1 << ADEN) | (1 << ADPS0) | (1 << ADPS1) | (1 << ADPS2);
    // Start the first ADC conversion
    ADCSRA |= (1 << ADSC);
}

void init_sensor_interrupts(void)
{
    // Enable ADC Interrupts
    ADCSRA |= (1 << ADIE);
    // Configure INT0 and INT1 to trigger on both rising and falling edges
    EICRA |= (1 << ISC00);
    EICRA |= (1 << ISC10);
    // Enable external interrupts INT0 and INT1
    EIMSK |= (1 << INT0);
    EIMSK |= (1 << INT1);
}

ISR(INT0_vect)
{
    if (PIND & (1 << PIR1))
    {
        left_pir_live = 1;
    }
    else
    {
        left_pir_live = 0;
    }
}

ISR(INT1_vect)
{
    if (PIND & (1 << PIR2))
    {
        right_pir_live = 1;
    }
    else
    {
        right_pir_live = 0;
    }
}

ISR(ADC_vect)
{
    if ((ADMUX & 0x0F) == 1) // ADC1 (PC1 - potentiometer)
    {
        battery_level = ADC;
        ADMUX = (ADMUX & 0xF0) | 0; // Switch to ADC0 (LDR)
    }
    else if ((ADMUX & 0x0F) == 0) // ADC0 (PC0 - LDR)
    {
        light_level = ADC;
        ADMUX = (ADMUX & 0xF0) | 1; // Switch to ADC1 (potentiometer)
    }
    // Start the next ADC conversion
    ADCSRA |= (1 << ADSC);
}