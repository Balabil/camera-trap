#include "ina219.h"
#include <avr/io.h>

#define REG_CONFIG   0x00
#define REG_SHUNT_V  0x01
#define REG_BUS_V    0x02

#define INA219_CONFIG_DEFAULT 0x399F
#define I2C_TIMEOUT           5000

// TWI Status Codes (upper 5 bits of TWSR)
#define TW_START       0x08
#define TW_REP_START   0x10
#define TW_MT_SLA_ACK  0x18
#define TW_MT_DATA_ACK 0x28
#define TW_MR_SLA_ACK  0x40

static void twi_init(void)
{
    TWSR = 0x00; // Prescaler = 1
    TWBR = 72;   // 100 kHz SCL at 16 MHz F_CPU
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

    uint8_t status = TWSR & 0xF8;
    if (status != TW_START && status != TW_REP_START) return 0;

    TWDR = addr_rw;
    TWCR = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait()) return 0;

    status = TWSR & 0xF8;
    // Check for SLA+W ACK (0x18) or SLA+R ACK (0x40)
    if (addr_rw & 0x01)
        return (status == TW_MR_SLA_ACK);
    else
        return (status == TW_MT_SLA_ACK);
}

static void twi_stop(void)
{
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    // Wait for STOP condition to finish before allowing another START
    uint16_t timeout = I2C_TIMEOUT;
    while (TWCR & (1 << TWSTO))
    {
        if (--timeout == 0) break;
    }
}

static uint8_t twi_write(uint8_t data)
{
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait()) return 0;

    return ((TWSR & 0xF8) == TW_MT_DATA_ACK);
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

static uint8_t ina219_write_reg(uint8_t reg, uint16_t value)
{
    if (!twi_start((INA219_ADDR << 1) | 0)) { twi_stop(); return 0; }
    if (!twi_write(reg))                    { twi_stop(); return 0; }
    if (!twi_write((uint8_t)(value >> 8)))  { twi_stop(); return 0; }
    if (!twi_write((uint8_t)(value & 0xFF))){ twi_stop(); return 0; }
    twi_stop();
    return 1;
}

static uint8_t ina219_read_reg(uint8_t reg, uint16_t *out_val)
{
    if (!twi_start((INA219_ADDR << 1) | 0)) { twi_stop(); return 0; }
    if (!twi_write(reg))                    { twi_stop(); return 0; }
    twi_stop();

    if (!twi_start((INA219_ADDR << 1) | 1)) { twi_stop(); return 0; }
    uint8_t msb = twi_read_ack();
    uint8_t lsb = twi_read_nack();
    twi_stop();

    *out_val = ((uint16_t)msb << 8) | lsb;
    return 1;
}

uint8_t init_ina219(void)
{
    twi_init();
    if (!ina219_write_reg(REG_CONFIG, INA219_CONFIG_DEFAULT))
    {
        return 0;
    }

    // Read back config register to verify the INA219 accepted 0x399F
    uint16_t verify = 0;
    if (!ina219_read_reg(REG_CONFIG, &verify))
    {
        return 0;
    }
    return (verify == INA219_CONFIG_DEFAULT);
}

uint16_t ina219_get_bus_voltage_mv(void)
{
    uint16_t raw = 0;
    if (!ina219_read_reg(REG_BUS_V, &raw)) return 0;
    return (raw >> 3) * 4;
}

int16_t ina219_get_current_tenths_ma(void)
{
    uint16_t raw = 0;
    if (!ina219_read_reg(REG_SHUNT_V, &raw)) return 0;
    // 10 uV / 0.1 Ohm = 0.1 mA per count (preserved as integer tenths of mA)
    return (int16_t)raw;
}

uint16_t ina219_get_power_mw(void)
{
    uint16_t bus_mv   = ina219_get_bus_voltage_mv();
    int16_t raw_shunt = ina219_get_current_tenths_ma();

    if (raw_shunt <= 0) return 0;
    return (uint16_t)(((int32_t)bus_mv * raw_shunt) / 10000L);
}