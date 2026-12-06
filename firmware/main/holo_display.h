/* Raw ST7789 240x240 SPI display driver for the HoloCubic panel.
 * Uses ESP-IDF SPI master directly (no Arduino/TFT_eSPI) and mirrors the
 * HoloCubic_Base pin map and ST7789 init sequence. */
#pragma once
#include <stddef.h>
#include <stdint.h>

#define HOLO_LCD_W 240
#define HOLO_LCD_H 240

void holo_display_init(void);
/* Open a rectangular pixel window and issue RAMWR. Subsequent
 * holo_display_write() calls stream pixels into it until the next window. */
void holo_display_set_window(int x, int y, int w, int h);
/* Stream raw bytes (already in panel byte order) to the current window. */
void holo_display_write(const void *data, size_t bytes);
/* Convert a little-endian RGB565 buffer to panel byte order and stream it. */
void holo_display_write_pixels(const uint16_t *px, size_t count);
