/*
- Main program for the wildlife camera project.
- Motion detection and camera control.
- Author: Nabil Ghayyda
*/

#include <avr/io.h>
#include <avr/interrupt.h>

#include "config.h"
#include "timer.h"
#include "sensors.h"
#include "actuators.h"

// State tracking variables for PIR settling and cooldown
static uint16_t left_pir_last_state = 0;
static uint16_t right_pir_last_state = 0;
static uint16_t left_settled = 0;
static uint16_t right_settled = 0;
static uint16_t left_changed_at_ms = 0;
static uint16_t right_changed_at_ms = 0;
static uint16_t now_ms = 0;

static uint8_t last_acted_left = 0;
static uint8_t last_acted_right = 0;
static uint16_t last_acted_at_ms = 0;

static void init_system(void)
{
    init_motion_sensors();
    init_ldr();
    init_servo();
    init_led();
    init_timer0();
    init_timer1();
    init_sensor_interrupts();
    init_timer0_interrupt();
    init_adc();
    sei();
}

static void update_pir_settled_states(void)
{
    cli();
    now_ms = millis_ms;

    if (left_pir_live != left_pir_last_state)
    {
        left_pir_last_state = left_pir_live;
        left_changed_at_ms = now_ms;
    }
    if (right_pir_live != right_pir_last_state)
    {
        right_pir_last_state = right_pir_live;
        right_changed_at_ms = now_ms;
    }

    left_settled = (now_ms - left_changed_at_ms >= SETTLE_MS) ? 1 : 0;
    right_settled = (now_ms - right_changed_at_ms >= SETTLE_MS) ? 1 : 0;
    sei();
}

static void handle_motion(void)
{
    if (!left_settled || !right_settled || holding != 0)
    {
        return;
    }

    if (!left_pir_last_state && !right_pir_last_state)
    {
        servo_set_position(SERVO_CENTRE_COUNTS);
        led_off();
        return;
    }

    // Avoid repeated triggering of the same PIR combination during cooldown
    if (last_acted_left == left_pir_last_state && last_acted_right == right_pir_last_state)
    {
        if (now_ms - last_acted_at_ms < REPEAT_COOLDOWN_MS)
        {
            return;
        }
    }

    last_acted_at_ms = now_ms;
    last_acted_left = left_pir_last_state;
    last_acted_right = right_pir_last_state;

    if (light_level < LDR_THRESHOLD)
    {
        led_on();
    }

    if (left_pir_last_state && !right_pir_last_state)
    {
        servo_set_position(SERVO_MIN_COUNTS);
    }
    else if (!left_pir_last_state && right_pir_last_state)
    {
        servo_set_position(SERVO_MAX_COUNTS);
    }
    else if (left_pir_last_state && right_pir_last_state)
    {
        servo_set_position(SERVO_CENTRE_COUNTS);
    }

    hold_started_at_ms = now_ms;
    holding = 1;
}

static void update_hold_state(void)
{
    cli();
    uint16_t hold_elapsed_ms = get_hold_elapsed_ms();
    if (holding && (hold_elapsed_ms >= HOLD_TIME_MS))
    {
        holding = 0;
        hold_started_at_ms = 0;
    }
    sei();
}

int main(void)
{
    init_system();

    while (1)
    {
        update_pir_settled_states();
        handle_motion();
        update_hold_state();
    }

    return 0;
}