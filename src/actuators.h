#ifndef ACTUATORS_H
#define ACTUATORS_H

#include <stdint.h>

void init_led(void);
void led_on(void);
void led_off(void);

void init_servo(void);
void init_timer1(void);
void servo_set_position(uint16_t counts);

#endif