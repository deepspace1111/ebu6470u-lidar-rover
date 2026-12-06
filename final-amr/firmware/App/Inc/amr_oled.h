#ifndef AMR_OLED_H
#define AMR_OLED_H

#include <stdbool.h>
#include <stdint.h>

/* SSD1306 128x64 panel on the shared I2C1 bus (0x3C). */
bool amr_oled_init(void);

/* Text is written into a 21 x 8 character frame buffer and pushed on flush. */
void amr_oled_clear(void);
void amr_oled_text(unsigned row, const char *text);
void amr_oled_value(unsigned row, const char *label, float value, unsigned decimals);
void amr_oled_flush(void);
bool amr_oled_present(void);

#endif
