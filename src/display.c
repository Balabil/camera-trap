#ifndef F_CPU
#define F_CPU 16000000UL
#endif

// Pin definitions must be declared BEFORE including "lcd.h"
#define D4 eS_PORTD4
#define D5 eS_PORTD5
#define D6 eS_PORTD6
#define D7 eS_PORTD7
#define RS eS_PORTB0
#define EN eS_PORTB2

#include <avr/io.h>
#include <util/delay.h>
#include <stdio.h>
#include "lcd.h"
#include "display.h"

void init_lcd(void)
{
    // Only set the 6 LCD pins as outputs 
    DDRD |= (1 << PD4) | (1 << PD5) | (1 << PD6) | (1 << PD7);
    DDRB |= (1 << PB0) | (1 << PB2);

    Lcd4_Init();
    Lcd4_Clear();
    _delay_ms(2); // Give the LCD some time to initialize before writing text

    Lcd4_Set_Cursor(1, 1);
    Lcd4_Write_String("Wildlife Cam");
    Lcd4_Set_Cursor(2, 1);
    Lcd4_Write_String("Initializing...");
}

void lcd_show_status(const char *line1, uint16_t ldr, uint16_t battery)
{
    char buf1[17];
    char buf2[17];
    
    // Convert battery ADC (0-1023) to a rough percentage (0-100%)
    uint8_t bat_pct = (uint8_t)((battery * 100UL) / 1023UL);

    // Pad both lines to exactly 16 chars to overwrite old text cleanly (no Lcd4_Clear)
    snprintf(buf1, sizeof(buf1), "%-16.16s", line1);
    snprintf(buf2, sizeof(buf2), "L:%4u  Bat:%3u%%", ldr, bat_pct);


    Lcd4_Set_Cursor(1, 0);
    Lcd4_Write_String((char *)buf1);
    Lcd4_Set_Cursor(2, 0);
    Lcd4_Write_String(buf2);
}

void lcd_show_message(const char *line1, const char *line2)
{
    char buf1[17];
    char buf2[17];

    snprintf(buf1, sizeof(buf1), "%-16.16s", line1);
    snprintf(buf2, sizeof(buf2), "%-16.16s", line2);

    Lcd4_Set_Cursor(1, 0);
    Lcd4_Write_String(buf1);
    Lcd4_Set_Cursor(2, 0);
    Lcd4_Write_String(buf2);
}

void lcd_show_idle_power(int16_t current_x10, uint16_t bus_mv)
{
    char buf2[17];

    // Clamp negative noise to 0 for display
    if (current_x10 < 0) current_x10 = 0;

    uint16_t ma_whole = (uint16_t)(current_x10 / 10);
    uint8_t  ma_frac  = (uint8_t)(current_x10 % 10);
    uint16_t v_whole  = bus_mv / 1000;
    uint16_t v_frac   = (bus_mv % 1000) / 10; // Two decimal places

    // Example: "14.5mA   4.98V  "
    snprintf(buf2, sizeof(buf2), "%u.%umA %u.%02uV", ma_whole, ma_frac, v_whole, v_frac);
    lcd_show_message("Status: IDLE", buf2);
}