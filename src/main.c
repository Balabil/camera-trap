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
void init_adc();
void init_timer0();
void init_timer1();
int get_hold_elapsed_ms();
// PIR sensor states
volatile uint8_t left_pir_live = 0;
volatile uint8_t right_pir_live = 0;
// Light sensor and fake battery level
volatile uint16_t light_level = 0;
volatile uint16_t battery_level = 0;

volatile uint16_t millis_ms = 0;
volatile uint16_t hold_started_at_ms = 0;
volatile uint8_t holding = 0;

const uint16_t LDR_THRESHOLD = 512;
const uint16_t ADC_MAX = 1023;
const uint16_t PWM_PERIOD_COUNTS = 40000;
const uint16_t SERVO_MIN_COUNTS = 2300;
const uint16_t SERVO_MAX_COUNTS = 3700;
const uint16_t SERVO_CENTRE_COUNTS = 3000;
const uint16_t SERVO_RANGE_COUNTS = 2000;

const uint16_t SETTLE_MS = 200; // Example settling time in timer0 counts
const uint16_t REPEAT_COOLDOWN_MS = 1000; // Example cooldown time for the same PIR combination
const uint16_t HOLD_TIME_MS = 10000; // Example hold time for the servo and LED after motion is detected

int get_hold_elapsed_ms()
{
    // Return the elapsed time since the last timer0 reset
    uint16_t elapsed = millis_ms - hold_started_at_ms;
    return elapsed;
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
    // Check PIR sensor state on PD2
    if (PIND & (1 << PIR1))
    {
        left_pir_live = 1;
    } else 
    {
        left_pir_live = 0;
    }
}

// Interrupt service routine for INT1
ISR(INT1_vect)
{
    // Check PIR sensor state on PIR2 (PD3)
    if (PIND & (1 << PIR2))
    {
        right_pir_live = 1;
    } else 
    {
        right_pir_live = 0;
    }
}

ISR(ADC_vect)
{
    // ADC conversion complete interrupt service routine
    // Read the ADC value from the selected ADC channel (connected to the potentiometer on PC1)
    // Check which ADC channel is currently selected
    if ((ADMUX & 0x0F) == 1) // ADC1 (PC1)
    {
        battery_level = ADC;
        // Switch to the next ADC channel (ADC0 for LDR)
        ADMUX = (ADMUX & 0xF0) | 0; // Select ADC0 (PC0)
    } 
    // Check if LDR (ADC0 / PC0) is selected
    else if ((ADMUX & 0x0F) == 0) // ADC0 (PC0)
    {
        light_level = ADC;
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
    millis_ms++;
}

int main(void)
{
    // Initialize elapsed time
    uint16_t hold_elapsed_ms = get_hold_elapsed_ms();
    uint16_t left_pir_last_state = 0;
    uint16_t right_pir_last_state = 0;
    uint16_t left_settled = 0;
    uint16_t right_settled = 0;
    uint16_t left_changed_at_ms = 0;
    uint16_t right_changed_at_ms = 0;
    uint16_t now_ms = 0;
    uint8_t last_acted_left = 0;
    uint8_t last_acted_right = 0;
    uint16_t last_acted_at_ms = 0;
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
        now_ms = millis_ms;
        // Work out the current combined PIR state (PIR1_high and PIR2_high)
        if(left_pir_live != left_pir_last_state)
        {
            left_pir_last_state = left_pir_live;
            left_changed_at_ms = now_ms;
        } 
        if(right_pir_live != right_pir_last_state)
        {
            right_pir_last_state = right_pir_live;
            right_changed_at_ms = now_ms;
        } 
        // Update PIR settled states based on the settling time
        left_settled = (now_ms - left_changed_at_ms >= SETTLE_MS) ? 1 : 0;
        right_settled = (now_ms - right_changed_at_ms >= SETTLE_MS) ? 1 : 0;
        sei(); // Re-enable global interrupts

        // Check if PIR sensors have settled and triggered motion
        if ((left_settled && right_settled) && holding == 0)
        {
            if(!left_pir_last_state && !right_pir_last_state)
            {
                // Move servo to the centre if no motion is detected
                OCR1A = SERVO_CENTRE_COUNTS;
                // Turn off the White LED
                PORTB &= ~(1 << LED);
                continue; // Skip the rest of the loop if no motion is detected
            }
            // Check against the previous combination used to avoid repeated triggering of the same combination
            if (last_acted_left == left_pir_last_state && last_acted_right == right_pir_last_state) {
                if (now_ms - last_acted_at_ms < REPEAT_COOLDOWN_MS)
                    continue; // Skip this iteration if the same combination was used previously
            }
            last_acted_at_ms = now_ms; // Reset the cooldown timer for the new combination
            last_acted_left = left_pir_last_state;
            last_acted_right = right_pir_last_state;
            // Check if ambient light is below the threshold
            if (light_level < LDR_THRESHOLD)
            {
                // Turn on the White LED
                PORTB |= (1 << LED);
            }

            if (left_pir_last_state && !right_pir_last_state)
            {
                // Move servo to the left
                OCR1A = SERVO_MIN_COUNTS;
            }
            else if (!left_pir_last_state && right_pir_last_state)
            {
                // Move servo to the right
                OCR1A = SERVO_MAX_COUNTS;
            }
            else if (left_pir_last_state && right_pir_last_state)
            {
                // Move servo to the centre
                OCR1A = SERVO_CENTRE_COUNTS;
            } 
            hold_started_at_ms = now_ms;
            holding = 1;
        }
        
        cli(); // Disable global interrupts temporarily to safely read timer0_counter
        hold_elapsed_ms = get_hold_elapsed_ms();
        if (holding && (hold_elapsed_ms >= HOLD_TIME_MS))
        {
            // Reset the hold state
            holding = 0;
            hold_started_at_ms = 0;
        }
        sei();
    }

    return 0;
}