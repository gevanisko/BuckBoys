#ifndef TFT_H
#define TFT_H

#include <stdint.h>

// 2.2" 240x320 SPI TFT (MSP2202, ILI9341 controller) on SPI0.
// Colors are 16-bit RGB565.

#define TFT_RGB(r, g, b)  ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

#define TFT_BLACK     0x0000
#define TFT_WHITE     0xFFFF
#define TFT_RED       0xF800
#define TFT_GREEN     0x07E0
#define TFT_BLUE      0x001F
#define TFT_YELLOW    0xFFE0
#define TFT_CYAN      0x07FF
#define TFT_MAGENTA   0xF81F
#define TFT_ORANGE    0xFD20
#define TFT_GRAY      0x8410
#define TFT_DARKGRAY  0x4208

// Reset and configure the display. Starts in landscape (320x240), black.
void tft_init(void);

// 0 = portrait, 1 = landscape, 2 = portrait flipped, 3 = landscape flipped
void tft_set_rotation(uint8_t rotation);
int  tft_width(void);
int  tft_height(void);

void tft_fill_screen(uint16_t color);
void tft_fill_rect(int x, int y, int w, int h, uint16_t color);
void tft_draw_pixel(int x, int y, uint16_t color);
void tft_draw_hline(int x, int y, int w, uint16_t color);
void tft_draw_vline(int x, int y, int h, uint16_t color);
void tft_draw_rect(int x, int y, int w, int h, uint16_t color);   // outline

// Text: 5x7 font in a 6x8 cell, scaled by size (1-8). Each character is
// drawn with its background, so redrawing text overwrites the old text
// without clearing first (no flicker).
void tft_draw_char(int x, int y, char c, uint16_t fg, uint16_t bg, uint8_t size);
void tft_draw_string(int x, int y, const char *s, uint16_t fg, uint16_t bg, uint8_t size);
void tft_printf(int x, int y, uint16_t fg, uint16_t bg, uint8_t size, const char *fmt, ...);

#endif