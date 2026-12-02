#ifndef INA219_H
#define INA219_H

#include <stdint.h>

#define INA219_ADDR 0x40

// Initializes TWI, writes config (0x399F), and reads it back to verify.
// Returns 1 on success, 0 if the INA219 did not ACK or config mismatch.
uint8_t init_ina219(void);

// Returns bus voltage in millivolts (mV)
uint16_t ina219_get_bus_voltage_mv(void);

// Returns current in 0.1 mA units (e.g., 125 = 12.5 mA) to preserve full 10 uV/0.1 Ohm resolution
int16_t ina219_get_current_tenths_ma(void);

// Returns power in milliwatts (mW)
uint16_t ina219_get_power_mw(void);

#endif