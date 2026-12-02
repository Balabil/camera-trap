#ifndef INA219_H
#define INA219_H

#include <stdint.h>

// Default 7-bit I2C address (A0 = GND, A1 = GND)
#define INA219_ADDR 0x40

// Initialize TWI (I2C) and configure INA219 for 32V, 2A range (0.1 Ohm shunt)
void ina219_init(void);

// Returns bus voltage in millivolts (mV)
uint16_t ina219_get_bus_voltage_mv(void);

// Returns current in milliamps (mA)
int16_t ina219_get_current_ma(void);

// Returns power in milliwatts (mW)
uint16_t ina219_get_power_mw(void);

#endif