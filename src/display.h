#ifndef DISPLAY_H
#define DISPLAY_H

#include <stdint.h>

void init_lcd(void);
void lcd_show_status(const char *line1, uint16_t ldr, uint16_t battery);

#endif