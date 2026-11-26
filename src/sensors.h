#ifndef SENSORS_H
#define SENSORS_H

#include <stdint.h>

extern volatile uint8_t left_pir_live;
extern volatile uint8_t right_pir_live;
extern volatile uint16_t light_level;
extern volatile uint16_t battery_level;

void init_motion_sensors(void);
void init_ldr(void);
void init_adc(void);
void init_sensor_interrupts(void);

#endif