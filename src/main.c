/*
 * Main program for the wildlife camera project.
 * Motion detection and camera control.
 * Author: Nabil Ghayyda
 * Description: Controls the wildlife camera based on motion detection.
 * 
 * Motion Sensor 1: PIR sensor for detecting movement. Mapped to PD2 (INT0)
 * Motion Sensor 2: Additional PIR sensor for detecting movement. Mapped to PD3 (INT1)
 * LDR: Light Dependent Resistor for ambient light sensing. Mapped to PC0
 * Servo: Controlled via PWM signal. Mapped to PB1
 * Potentiometer: Used for a fake power level. Mapped to PC1
 * ESP32-S3: Used to take pictures when motion is detected. Connected via UART (PD0 for RX, PD1 for TX)
 * White LED: Used for illumination when motion is detected. (PB5)
 * LCD: Used to display status information. Connected via appropriate GPIO pins. (Half-duplex) (Mapped )
 */

#include <avr/io.h>
#include <util/delay.h>
#include <avr/interrupt.h>

#define PIR1 PD2
#define PIR2 PD3
#define LDR PC0
#define POT PC1
#define LED PB5
#define SERVO_PIN PB1

void init_motion_sensors();
void init_led();
void init_ldr();
void init_servo();
void init_interrupts();
void init_timer1();
void init_adc();
void init_timer0();
int get_elapsed_time();
// Define bool for motion detection flag
volatile uint8_t PIR1_triggered = 0;
volatile uint8_t PIR2_triggered = 0;
// Flag to check if PIR sensors are high (triggered)
volatile uint8_t PIR1_high = 0;
volatile uint8_t PIR2_high = 0;
// Settled flag for PIR sensors
volatile uint8_t PIR1_settled = 0;
volatile uint8_t PIR2_settled = 0;
volatile uint16_t ldr_value = 0;
volatile uint16_t pot_value = 0;
volatile uint16_t timer0_counter = 0;
volatile uint16_t current_timer0_counter = 0;
volatile uint8_t timer0_active = 0;

const uint16_t LDR_THRESHOLD = 512;
const uint16_t ADC_MAX = 1023;
const uint16_t PWM_PERIOD_COUNTS = 40000;
const uint16_t SERVO_MIN_COUNTS = 2300;
const uint16_t SERVO_MAX_COUNTS = 3700;
const uint16_t SERVO_CENTRE_COUNTS = 3000;
const uint16_t SERVO_RANGE_COUNTS = 2000;
const uint16_t PIR_SETTLING_TIME_MS = 200; // Example settling time in timer0 counts

int get_elapsed_time()
{
    // Return the elapsed time since the last timer0 reset
    cli(); // Disable global interrupts temporarily to safely read timer0_counter
    uint16_t elapsed = timer0_counter - current_timer0_counter;
    sei(); // Re-enable global interrupts
    return elapsed;
}

int main(void)
{
    uint16_t elapsed_time = get_elapsed_time();
    uint16_t pir1_prev_state = 0;
    uint16_t pir2_prev_state = 0;
    uint16_t changed_at_ms = 0;
    uint16_t current_time_ms = 0;
    uint16_t combination_held_time_ms = 0;
    // Initialize motion sensors
    init_motion_sensors();
    // Initialise LDR (Light Dependent Resistor) for ambient light sensing
    init_ldr();
    // Initialize servo pin as output
    init_servo();
    // Initialize LED
    init_led();
    // init timer0 for how long the LED and servo should stay active after motion is detected
    init_timer0();
    // init Timer1 for PWM control of the servo
    init_timer1();
    // Initialize interrupts
    init_interrupts();
    // Initialize ADC
    init_adc();
    // Enable global interrupts
    sei();

    // put your main code here, to run repeatedly:
    while (1)
    {
        // Update PIR sensor settled times
        cli(); // Disable global interrupts temporarily to safely update PIR settled times
        current_time_ms = timer0_counter;
        // Work out the current combined PIR state (PIR1_high and PIR2_high)
        if(PIR1_high != pir1_prev_state && PIR2_high != pir2_prev_state)
        {
            pir1_prev_state = PIR1_high;
            pir2_prev_state = PIR2_high;
            changed_at_ms = current_time_ms;
        } else {
            // Get the duration for which the combination has been held
            combination_held_time_ms = current_time_ms - changed_at_ms;
            if (combination_held_time_ms >= PIR_SETTLING_TIME_MS) {
                PIR1_settled = 1;
                PIR2_settled = 1;
            }
        }

        sei(); // Re-enable global interrupts
        // Check if motion is detected & timer0 is not active
        if ((PIR1_triggered || PIR2_triggered) && timer0_active == 0)
        {
            // Check if ambient light is below the threshold
            if (ldr_value < LDR_THRESHOLD)
            {
                // Turn on the White LED
                PORTB |= (1 << LED);
            }

            if (PIR1_triggered && !PIR2_triggered)
            {
                // Move servo to the left
                OCR1A = SERVO_MIN_COUNTS;
            }
            else if (!PIR1_triggered && PIR2_triggered)
            {
                // Move servo to the right
                OCR1A = SERVO_MAX_COUNTS;
            }
            else
            {
                // Move servo to the centre
                OCR1A = SERVO_CENTRE_COUNTS;
            }
            current_timer0_counter = timer0_counter;
            timer0_active = 1;
        }
        else if(timer0_active == 0)
        {
            // Turn off the White LED
            PORTB &= ~(1 << LED);
            // Move servo to the centre
            OCR1A = SERVO_CENTRE_COUNTS;
        }
        
        cli(); // Disable global interrupts temporarily to safely read timer0_counter
        elapsed_time = get_elapsed_time();
        if (timer0_active && (elapsed_time >= 3000))
        {
            // Reset the timer0 state
            timer0_active = 0;
            current_timer0_counter = 0;
        }
        sei();
    }

    return 0;
}
void init_timer0()
{
    // Configure timer0 for CTC mode with a suitable prescaler
    TCCR0A |= (1 << WGM01); // Set CTC mode
    TCCR0B |= (1 << CS01) | (1 << CS00); // Set prescaler to 64
    OCR0A = 249; // Set compare value for desired timing (1ms with 16MHz clock and prescaler 64)
    // Initialize the counter
    TCNT0 = 0;
}

void init_motion_sensors()
{
    // Configure PD2 (INT0) as input for PIR sensor
    DDRD &= ~(1 << PIR1); // Clear the PD2 bit to set it as input
    // Configure PD3 (INT1) as input for PIR sensor
    DDRD &= ~(1 << PIR2); // Clear the PD3 bit to set it as input
}

void init_led()
{
    // Configure PB5 as output for White LED
    DDRB |= (1 << LED); // Set the PB5 bit to set it as output
}

void init_ldr()
{
    // Configure PC0 as input for LDR
    DDRC &= ~(1 << PC0); // Clear the PC0 bit to set it as input

}

void init_servo()
{
    // Initialize servo pin as output
    DDRB |= (1 << SERVO_PIN);
    // Initialize servo to the centre position
    OCR1A = SERVO_CENTRE_COUNTS;
}

void init_timer1() {
    // Configure timer control register for Fast PWM mode in non-inverting mode for OC1A 
    TCCR1A |= (1 << WGM11) | (1 << COM1A1);
    // Configure the prescaler to 1 - need a 50hz signal, clock is 16MHz, so 1/16,000,000 x1000 = 0.0000625mS per tick, a 50hz signal requires 20mS per cycle
    // 20mS/0.0000625mS = 320,000 - this won't work as can't count up to 320,000 in a 16-bit clock. 
    // Configure the prescaler to 8 - need a 50hz signal, clock is (16MHz/8), so 1/2,000,000 x1000 = 0.0005mS per tick, a 50hz signal requires 20mS per cycle
    // 20mS/0.0005mS = 40,000 - this will work as the 16-bit timer can count up to the required 40000 ticks per cycle! 
    // Need to also set WGM13 & WGM12 to set timer1 in fastPWM mode
    // Set the TOP value TOP = counts (40000) - 1
    ICR1 = PWM_PERIOD_COUNTS - 1; 
    TCCR1B |= (1 << WGM13) | (1 << WGM12) | (1 << CS11); 
}

void init_interrupts()
{
    // Enable ADC Interrupts
    ADCSRA |= (1 << ADIE);
    // Configure the external interrupt of INT0 to be generated on the rising and falling edges
    EICRA |= (1 << ISC00); // Set ISC00 to trigger on both rising and falling edges
    // Configure the external interrupt of INT1 to be generated on the rising and falling edges
    EICRA |= (1 << ISC10); // Set ISC10 to trigger on both rising and falling edges
    // Enable external interrupt INT0 and INT1
    EIMSK |= (1 << INT0);
    EIMSK |= (1 << INT1);
    // Turn on interrupts for Timer0
    TIMSK0 |= (1 << OCIE0A); // Enable Timer0 compare match interrupt
}

void init_adc() {
    // Set reference voltage = VCC (5V)
    ADMUX |= (1 << REFS0);
    // Clear MUX3:0 to ensure the ADC accesses ADC0 (ADC0 mapped to PC0)
    ADMUX &= ~((1 << MUX0) | (1 << MUX1) | (1 << MUX2) | (1 << MUX3));
    // Enable ADC + set ADC prescaler to 128 (ADC runs at 125kHz)
    ADCSRA |= (1 << ADEN) | (1 << ADPS0) | (1 << ADPS1) | (1 << ADPS2);
    // Start the first ADC conversion
    ADCSRA |= (1 << ADSC);
}

// Interrupt service routine for INT0
ISR(INT0_vect)
{
    PIR1_triggered = 1;
    // Check PIR sensor state on PD2
    if (PIND & (1 << PIR1))
    {
        PIR1_high = 1;
    } else 
    {
        PIR1_high = 0;
    }
}

// Interrupt service routine for INT1
ISR(INT1_vect)
{
    PIR2_triggered = 1;
    // Check PIR sensor state on PIR2 (PD3)
    if (PIND & (1 << PIR2))
    {
        PIR2_high = 1;
    } else 
    {
        PIR2_high = 0;
    }
}

ISR(ADC_vect)
{
    // ADC conversion complete interrupt service routine
    // Read the ADC value from the selected ADC channel (connected to the potentiometer on PC1)
    // Check which ADC channel is currently selected
    if ((ADMUX & 0x0F) == 1) // ADC1 (PC1)
    {
        pot_value = ADC;
        // Switch to the next ADC channel (ADC0 for LDR)
        ADMUX = (ADMUX & 0xF0) | 0; // Select ADC0 (PC0)
    } 
    // Check if LDR (ADC0 / PC0) is selected
    else if ((ADMUX & 0x0F) == 0) // ADC0 (PC0)
    {
        ldr_value = ADC;
        // Switch to the next ADC channel (ADC1 for potentiometer)
        ADMUX = (ADMUX & 0xF0) | 1; // Select ADC1 (PC1)
    }
    // Start the next ADC conversion
    ADCSRA |= (1 << ADSC);
}

ISR(TIMER0_COMPA_vect)
{
    // Timer0 compare match interrupt service routine
    // This can be used to turn off the LED and servo after a certain duration
    timer0_counter++;
}