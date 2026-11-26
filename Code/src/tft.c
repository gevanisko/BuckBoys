// Driver for the 2.2" SPI TFT (MSP2202, ILI9341 controller, 240x320).
//
// Talking to the ILI9341:
//   - DC low  = the byte is a command, DC high = the bytes are data
//   - To draw: set a column range (CASET) and row range (PASET), send
//     RAMWR, then stream 2 bytes (RGB565, high byte first) per pixel.
//     The controller fills the window left-to-right, top-to-bottom.

#include <stdio.h>
#include <stdarg.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "tft.h"

// ---------------- Pins (SPI0) ----------------
#define TFT_SPI    spi0
#define TFT_CS     17      // driven as a plain GPIO
#define TFT_SCK    18      // SPI0 SCK
#define TFT_MOSI   19      // SPI0 TX  -> display SDI
#define TFT_MISO   20      // SPI0 RX  <- display SDO (not needed for drawing)
#define TFT_DC     15
#define TFT_RST    16

#define TFT_BAUD   25000000   // 150 MHz / 6; try 50 MHz once everything works

// ---------------- ILI9341 commands ----------------
#define ILI_SLPOUT  0x11
#define ILI_DISPON  0x29
#define ILI_CASET   0x2A
#define ILI_PASET   0x2B
#define ILI_RAMWR   0x2C
#define ILI_MADCTL  0x36
#define ILI_COLMOD  0x3A

#define MADCTL_MY   0x80
#define MADCTL_MX   0x40
#define MADCTL_MV   0x20
#define MADCTL_BGR  0x08      // panel is BGR; remove if red and blue look swapped

#define DELAY_FLAG  0x80      // in the init table: wait 150 ms after this command

// Init table: command, number of data bytes (| DELAY_FLAG), data...
// Power, VCOM and gamma values are the commonly used ILI9341 settings.
static const uint8_t init_cmds[] = {
    0xEF, 3, 0x03, 0x80, 0x02,
    0xCF, 3, 0x00, 0xC1, 0x30,              // power control B
    0xED, 4, 0x64, 0x03, 0x12, 0x81,        // power on sequence
    0xE8, 3, 0x85, 0x00, 0x78,              // driver timing A
    0xCB, 5, 0x39, 0x2C, 0x00, 0x34, 0x02,  // power control A
    0xF7, 1, 0x20,                          // pump ratio
    0xEA, 2, 0x00, 0x00,                    // driver timing B
    0xC0, 1, 0x23,                          // power control 1
    0xC1, 1, 0x10,                          // power control 2
    0xC5, 2, 0x3E, 0x28,                    // VCOM control 1
    0xC7, 1, 0x86,                          // VCOM control 2
    ILI_MADCTL, 1, MADCTL_MX | MADCTL_BGR,  // memory access (rotation set later)
    0x37, 1, 0x00,                          // vertical scroll start
    ILI_COLMOD, 1, 0x55,                    // 16 bits per pixel
    0xB1, 2, 0x00, 0x18,                    // frame rate 79 Hz
    0xB6, 3, 0x08, 0x82, 0x27,              // display function control
    0xF2, 1, 0x00,                          // 3-gamma off
    0x26, 1, 0x01,                          // gamma curve 1
    0xE0, 15, 0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E, 0xF1,
              0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00,     // positive gamma
    0xE1, 15, 0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31, 0xC1,
              0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F,     // negative gamma
    ILI_SLPOUT, 0 | DELAY_FLAG,             // wake up
    ILI_DISPON, 0 | DELAY_FLAG,             // display on
    0x00                                    // end of table
};

// 5x7 font, ASCII 0x20-0x7E. 5 bytes per character, one per column,
// bit 0 = top row.
static const uint8_t font5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00}, // ' ' ! "
    {0x14,0x7F,0x14,0x7F,0x14}, {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, // # $ %
    {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00}, {0x00,0x1C,0x22,0x41,0x00}, // & ' (
    {0x00,0x41,0x22,0x1C,0x00}, {0x08,0x2A,0x1C,0x2A,0x08}, {0x08,0x08,0x3E,0x08,0x08}, // ) * +
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, // , - .
    {0x20,0x10,0x08,0x04,0x02}, {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, // / 0 1
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31}, {0x18,0x14,0x12,0x7F,0x10}, // 2 3 4
    {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03}, // 5 6 7
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00}, // 8 9 :
    {0x00,0x56,0x36,0x00,0x00}, {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14}, // ; < =
    {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06}, {0x32,0x49,0x79,0x41,0x3E}, // > ? @
    {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22}, // A B C
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01}, // D E F
    {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, // G H I
    {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40}, // J K L
    {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E}, // M N O
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46}, // P Q R
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, // S T U
    {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63}, // V W X
    {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00}, // Y Z [
    {0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04}, // \ ] ^
    {0x40,0x40,0x40,0x40,0x40}, {0x00,0x01,0x02,0x04,0x00}, {0x20,0x54,0x54,0x54,0x78}, // _ ` a
    {0x7F,0x48,0x44,0x44,0x38}, {0x38,0x44,0x44,0x44,0x20}, {0x38,0x44,0x44,0x48,0x7F}, // b c d
    {0x38,0x54,0x54,0x54,0x18}, {0x08,0x7E,0x09,0x01,0x02}, {0x0C,0x52,0x52,0x52,0x3E}, // e f g
    {0x7F,0x08,0x04,0x04,0x78}, {0x00,0x44,0x7D,0x40,0x00}, {0x20,0x40,0x44,0x3D,0x00}, // h i j
    {0x7F,0x10,0x28,0x44,0x00}, {0x00,0x41,0x7F,0x40,0x00}, {0x7C,0x04,0x18,0x04,0x78}, // k l m
    {0x7C,0x08,0x04,0x04,0x78}, {0x38,0x44,0x44,0x44,0x38}, {0x7C,0x14,0x14,0x14,0x08}, // n o p
    {0x08,0x14,0x14,0x18,0x7C}, {0x7C,0x08,0x04,0x04,0x08}, {0x48,0x54,0x54,0x54,0x20}, // q r s
    {0x04,0x3F,0x44,0x40,0x20}, {0x3C,0x40,0x40,0x20,0x7C}, {0x1C,0x20,0x40,0x20,0x1C}, // t u v
    {0x3C,0x40,0x30,0x40,0x3C}, {0x44,0x28,0x10,0x28,0x44}, {0x0C,0x50,0x50,0x50,0x3C}, // w x y
    {0x44,0x64,0x54,0x4C,0x44}, {0x00,0x08,0x36,0x41,0x00}, {0x00,0x00,0x7F,0x00,0x00}, // z { |
    {0x00,0x41,0x36,0x08,0x00}, {0x08,0x04,0x08,0x10,0x08},                             // } ~
};

static int tft_w = 320;
static int tft_h = 240;

// ---------------- Low-level SPI ----------------
static inline void cs_low(void)  { gpio_put(TFT_CS, 0); }
static inline void cs_high(void) { gpio_put(TFT_CS, 1); }

// Send a command byte, then optional data bytes
static void write_cmd(uint8_t cmd, const uint8_t *data, size_t len) {
    cs_low();
    gpio_put(TFT_DC, 0);                       // command
    spi_write_blocking(TFT_SPI, &cmd, 1);
    if (len) {
        gpio_put(TFT_DC, 1);                   // data
        spi_write_blocking(TFT_SPI, data, len);
    }
    cs_high();
}

// Select a rectangle and start a pixel write. Leaves CS low and DC high:
// the caller streams pixels and then calls cs_high().
static void begin_window(int x0, int y0, int x1, int y1) {
    uint8_t ca[4] = { (uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1 };
    uint8_t pa[4] = { (uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1 };
    write_cmd(ILI_CASET, ca, 4);
    write_cmd(ILI_PASET, pa, 4);

    uint8_t cmd = ILI_RAMWR;
    cs_low();
    gpio_put(TFT_DC, 0);
    spi_write_blocking(TFT_SPI, &cmd, 1);
    gpio_put(TFT_DC, 1);
}

// Send the same color 'count' times
static void push_color(uint16_t color, uint32_t count) {
    static uint8_t buf[512];                   // 256 pixels
    for (int i = 0; i < (int)sizeof buf; i += 2) {
        buf[i]     = (uint8_t)(color >> 8);
        buf[i + 1] = (uint8_t)color;
    }
    while (count) {
        uint32_t n = (count > 256) ? 256 : count;
        spi_write_blocking(TFT_SPI, buf, n * 2);
        count -= n;
    }
}

// ---------------- Setup ----------------
void tft_init(void) {
    spi_init(TFT_SPI, TFT_BAUD);
    spi_set_format(TFT_SPI, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(TFT_SCK,  GPIO_FUNC_SPI);
    gpio_set_function(TFT_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(TFT_MISO, GPIO_FUNC_SPI);

    gpio_init(TFT_CS);  gpio_set_dir(TFT_CS,  GPIO_OUT); gpio_put(TFT_CS, 1);
    gpio_init(TFT_DC);  gpio_set_dir(TFT_DC,  GPIO_OUT); gpio_put(TFT_DC, 1);
    gpio_init(TFT_RST); gpio_set_dir(TFT_RST, GPIO_OUT);

    // Hardware reset
    gpio_put(TFT_RST, 1); sleep_ms(5);
    gpio_put(TFT_RST, 0); sleep_ms(20);
    gpio_put(TFT_RST, 1); sleep_ms(150);

    // Run the init table
    const uint8_t *p = init_cmds;
    uint8_t cmd;
    while ((cmd = *p++) != 0x00) {
        uint8_t info = *p++;
        uint8_t n = info & 0x7F;
        write_cmd(cmd, p, n);
        p += n;
        if (info & DELAY_FLAG) sleep_ms(150);
    }

    tft_set_rotation(3);                       // landscape
    tft_fill_screen(TFT_BLACK);
}

void tft_set_rotation(uint8_t rotation) {
    uint8_t m;
    switch (rotation & 3) {
        case 0:  m = MADCTL_MX | MADCTL_BGR;                         tft_w = 240; tft_h = 320; break;
        case 1:  m = MADCTL_MV | MADCTL_BGR;                         tft_w = 320; tft_h = 240; break;
        case 2:  m = MADCTL_MY | MADCTL_BGR;                         tft_w = 240; tft_h = 320; break;
        default: m = MADCTL_MX | MADCTL_MY | MADCTL_MV | MADCTL_BGR; tft_w = 320; tft_h = 240; break;
    }
    write_cmd(ILI_MADCTL, &m, 1);
}

int tft_width(void)  { return tft_w; }
int tft_height(void) { return tft_h; }

// ---------------- Shapes ----------------
void tft_fill_rect(int x, int y, int w, int h, uint16_t color) {
    // clip to the screen
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > tft_w) w = tft_w - x;
    if (y + h > tft_h) h = tft_h - y;
    if (w <= 0 || h <= 0) return;

    begin_window(x, y, x + w - 1, y + h - 1);
    push_color(color, (uint32_t)w * (uint32_t)h);
    cs_high();
}

void tft_fill_screen(uint16_t color)                     { tft_fill_rect(0, 0, tft_w, tft_h, color); }
void tft_draw_pixel(int x, int y, uint16_t color)        { tft_fill_rect(x, y, 1, 1, color); }
void tft_draw_hline(int x, int y, int w, uint16_t color) { tft_fill_rect(x, y, w, 1, color); }
void tft_draw_vline(int x, int y, int h, uint16_t color) { tft_fill_rect(x, y, 1, h, color); }

void tft_draw_rect(int x, int y, int w, int h, uint16_t color) {
    tft_draw_hline(x, y, w, color);
    tft_draw_hline(x, y + h - 1, w, color);
    tft_draw_vline(x, y, h, color);
    tft_draw_vline(x + w - 1, y, h, color);
}

// ---------------- Text ----------------
void tft_draw_char(int x, int y, char c, uint16_t fg, uint16_t bg, uint8_t size) {
    if (size < 1) size = 1;
    if (size > 8) size = 8;
    if (c < 0x20 || c > 0x7E) c = '?';

    int w = 6 * size;                          // 5 columns + 1 space column
    int h = 8 * size;                          // 7 rows + 1 space row
    if (x < 0 || y < 0 || x + w > tft_w || y + h > tft_h) return;   // skip if off-screen

    const uint8_t *glyph = font5x7[c - 0x20];
    uint8_t line[6 * 8 * 2];                   // one scaled pixel row, max size 8

    begin_window(x, y, x + w - 1, y + h - 1);
    for (int row = 0; row < 8; row++) {
        int n = 0;
        for (int col = 0; col < 6; col++) {
            bool on = (col < 5) && ((glyph[col] >> row) & 1);
            uint16_t color = on ? fg : bg;
            for (int s = 0; s < size; s++) {
                line[n++] = (uint8_t)(color >> 8);
                line[n++] = (uint8_t)color;
            }
        }
        for (int s = 0; s < size; s++)         // repeat the row 'size' times
            spi_write_blocking(TFT_SPI, line, n);
    }
    cs_high();
}

void tft_draw_string(int x, int y, const char *s, uint16_t fg, uint16_t bg, uint8_t size) {
    int start_x = x;
    for (; *s; s++) {
        if (*s == '\n') {                      // new line
            x = start_x;
            y += 8 * size;
            continue;
        }
        tft_draw_char(x, y, *s, fg, bg, size);
        x += 6 * size;
    }
}

void tft_printf(int x, int y, uint16_t fg, uint16_t bg, uint8_t size, const char *fmt, ...) {
    char buf[64];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    tft_draw_string(x, y, buf, fg, bg, size);
}