#ifndef CONFIG_H
#define CONFIG_H

#include <avr/io.h>

// Pin Definitions
#define PIR1    PD2
#define PIR2    PD3
#define LDR     PC0
#define POT     PC1
#define LED     PB5
#define SERVO   PB1

// Thresholds and PWM Constants
static const uint16_t LDR_THRESHOLD       = 512;
static const uint16_t ADC_MAX             = 1023;
static const uint16_t PWM_PERIOD_COUNTS   = 40000;
static const uint16_t SERVO_MIN_COUNTS    = 2300;
static const uint16_t SERVO_MAX_COUNTS    = 3700;
static const uint16_t SERVO_CENTRE_COUNTS = 3000;
static const uint16_t SERVO_RANGE_COUNTS  = 2000;

// Timing Constants (ms)
static const uint16_t SETTLE_MS          = 200;
static const uint16_t REPEAT_COOLDOWN_MS = 1000;
static const uint16_t HOLD_TIME_MS       = 10000;

#endif // CONFIG_H