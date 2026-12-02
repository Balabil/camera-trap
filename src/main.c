/*
- Main program for the wildlife camera project.
- Motion detection and camera control.
- Author: Nabil Ghayyda
*/

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>

#include "config.h"
#include "timer.h"
#include "sensors.h"
#include "actuators.h"
#include "usart.h"
#include "display.h"
#include "ina219.h"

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

static const uint16_t SERVO_MOVE_MS = 500;
static uint8_t  capture_pending = 0;
static uint16_t capture_scheduled_at_ms = 0;
static uint16_t pending_ldr = 0;
static uint16_t last_idle_sample_ms = 0;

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
    init_usart();
    init_lcd();
    init_ina219();
    set_sleep_mode(SLEEP_MODE_IDLE);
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

    cli();
    uint16_t current_ldr = light_level;
    uint16_t current_battery = battery_level;
    sei();

    if (current_ldr < LDR_THRESHOLD)
    {
        led_on();
    }

    if (left_pir_last_state && !right_pir_last_state)
    {
        servo_set_position(SERVO_MIN_COUNTS);
        lcd_show_status("Motion: LEFT", current_ldr, current_battery);
    }
    else if (!left_pir_last_state && right_pir_last_state)
    {
        servo_set_position(SERVO_MAX_COUNTS);
        lcd_show_status("Motion: RIGHT", current_ldr, current_battery);
    }
    else if (left_pir_last_state && right_pir_last_state)
    {
        servo_set_position(SERVO_CENTRE_COUNTS);
        lcd_show_status("Motion: CENTRE", current_ldr, current_battery);
    }

    pending_ldr = current_ldr;
    capture_scheduled_at_ms = now_ms;
    capture_pending = 1;

    hold_started_at_ms = now_ms;
    holding = 1;
}

static void update_hold_state(void)
{
    uint8_t hold_expired = 0;
    uint16_t current_ldr = 0;
    uint16_t current_battery = 0;

    cli();
    uint16_t hold_elapsed_ms = get_hold_elapsed_ms();
    if (holding && (hold_elapsed_ms >= HOLD_TIME_MS))
    {
        holding = 0;
        hold_started_at_ms = 0;
        current_ldr = light_level;
        current_battery = battery_level;
        hold_expired = 1;
    }
    sei();

    // Perform slow LCD write with interrupts enabled
    if (hold_expired)
    {
        lcd_show_status("Status: IDLE", current_ldr, current_battery);
    }
}

static void handle_pending_capture(void)
{
    if (capture_pending && (now_ms - capture_scheduled_at_ms >= SERVO_MOVE_MS))
    {
        capture_pending = 0;
        uint16_t power_mw = ina219_get_power_mw();
        USART_send_capture_request(pending_ldr, power_mw);
    }
}

static void update_idle_power_display(void)
{
    if (!holding && (now_ms - last_idle_sample_ms >= 1000))
    {
        last_idle_sample_ms = now_ms;
        int16_t current_x10 = ina219_get_current_tenths_ma(); // e.g., 145 = 14.5 mA
        uint16_t bus_mv = ina219_get_bus_voltage_mv();    // e.g., 4980 = 4.98 V
        // Format and display on LCD, e.g.: "%d.%dmA %u.%02uV"
    }
}

int main(void)
{
    init_system();

    while (1)
    {
        update_pir_settled_states();
        handle_motion();
        update_hold_state();
        handle_pending_capture();
        update_idle_power_display();

        // Enter IDLE sleep mode to save power
        sleep_mode();
    }

    return 0;
}