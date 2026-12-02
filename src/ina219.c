/*
 * Bare-metal AVR TWI (I2C) driver for the INA219 (uncalibrated / direct read).
 * Uses raw Shunt Voltage (10 uV/LSB) with R_shunt = 0.1 Ohm -> 0.1 mA/LSB,
 * and Bus Voltage (4 mV/LSB).
 */

#include "ina219.h"
#include <avr/io.h>

// INA219 Register Addresses
#define REG_CONFIG   0x00
#define REG_SHUNT_V  0x01
#define REG_BUS_V    0x02

// 32V range, +/-320mV gain (/8), 12-bit bus & shunt ADC, continuous mode
#define INA219_CONFIG_DEFAULT 0x399F

#define I2C_TIMEOUT 5000

static void twi_init(void)
{
    // 100 kHz SCL with 16 MHz F_CPU
    TWSR = 0x00;
    TWBR = 72;
    TWCR = (1 << TWEN);
}

static uint8_t twi_wait(void)
{
    uint16_t timeout = I2C_TIMEOUT;
    while (!(TWCR & (1 << TWINT)))
    {
        if (--timeout == 0) return 0;
    }
    return 1;
}

static uint8_t twi_start(uint8_t addr_rw)
{
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    if (!twi_wait()) return 0;

    TWDR = addr_rw;
    TWCR = (1 << TWINT) | (1 << TWEN);
    return twi_wait();
}

static void twi_stop(void)
{
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
}

static uint8_t twi_write(uint8_t data)
{
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    return twi_wait();
}

static uint8_t twi_read_ack(void)
{
    TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA);
    if (!twi_wait()) return 0;
    return TWDR;
}

static uint8_t twi_read_nack(void)
{
    TWCR = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait()) return 0;
    return TWDR;
}

static void ina219_write_reg(uint8_t reg, uint16_t value)
{
    if (!twi_start((INA219_ADDR << 1) | 0)) { twi_stop(); return; }
    twi_write(reg);
    twi_write((uint8_t)(value >> 8));
    twi_write((uint8_t)(value & 0xFF));
    twi_stop();
}

static uint16_t ina219_read_reg(uint8_t reg)
{
    if (!twi_start((INA219_ADDR << 1) | 0)) { twi_stop(); return 0; }
    twi_write(reg);
    twi_stop();

    if (!twi_start((INA219_ADDR << 1) | 1)) { twi_stop(); return 0; }
    uint8_t msb = twi_read_ack();
    uint8_t lsb = twi_read_nack();
    twi_stop();

    return ((uint16_t)msb << 8) | lsb;
}

void ina219_init(void)
{
    twi_init();
    ina219_write_reg(REG_CONFIG, INA219_CONFIG_DEFAULT);
}

uint16_t ina219_get_bus_voltage_mv(void)
{
    uint16_t raw = ina219_read_reg(REG_BUS_V);
    return (raw >> 3) * 4;
}

int16_t ina219_get_current_ma(void)
{
    int16_t raw_shunt = (int16_t)ina219_read_reg(REG_SHUNT_V);
    // 10 uV / 0.1 Ohm = 0.1 mA per count
    return raw_shunt / 10;
}

uint16_t ina219_get_power_mw(void)
{
    uint16_t bus_mv   = ina219_get_bus_voltage_mv();
    int16_t raw_shunt = (int16_t)ina219_read_reg(REG_SHUNT_V);

    if (raw_shunt <= 0) return 0;

    // P (mW) = bus_mv * (raw_shunt * 0.1 mA) / 1000 = (bus_mv * raw_shunt) / 10000
    return (uint16_t)(((int32_t)bus_mv * raw_shunt) / 10000L);
}