#ifndef DISPLAY_H
#define DISPLAY_H

#include <stdint.h>

void init_lcd(void);
void lcd_show_status(const char *line1, uint16_t ldr, uint16_t battery);
void lcd_show_message(const char *line1, const char *line2);
void lcd_show_idle_power(int16_t current_x10, uint16_t bus_mv);

#endif