#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"      // gpio_init, sleep_ms, stdio, etc.
#include "hardware/gpio.h"    // full GPIO API
#include "hardware/pwm.h"     // when you add PWM for the buck converter
#include "hardware/adc.h"
#include "buck_adc.h"    // when you add ADC sensing
#include "buck_pwm.h"
#include "buck_adc.h"
#include "buck_SD_logger.h"


// TFT display test. Use as src/main.c temporarily.
//   1. Full-screen color fills  -> checks every pixel and the color order
//   2. Corner squares + border  -> checks orientation and edges
//   3. Text in several sizes    -> checks the font
//   4. Mock power readout       -> numbers updating in place, loops forever
#include <math.h>
#include "pico/stdlib.h"
#include "tft.h"

static void color_test(void) {
    const uint16_t colors[] = { TFT_RED, TFT_GREEN, TFT_BLUE, TFT_WHITE, TFT_BLACK };
    const char *names[]     = { "RED",   "GREEN",   "BLUE",   "WHITE",   "BLACK"   };

    for (int i = 0; i < 5; i++) {
        tft_fill_screen(colors[i]);
        uint16_t text = (colors[i] == TFT_WHITE) ? TFT_BLACK : TFT_WHITE;
        tft_draw_string(10, 10, names[i], text, colors[i], 4);
        sleep_ms(1000);
    }
}

static void orientation_test(void) {
    int w = tft_width(), h = tft_height();
    tft_fill_screen(TFT_BLACK);
    tft_draw_rect(0, 0, w, h, TFT_WHITE);              // 1-pixel border on every edge

    tft_fill_rect(0,      0,      24, 24, TFT_RED);    // top-left
    tft_fill_rect(w - 24, 0,      24, 24, TFT_GREEN);  // top-right
    tft_fill_rect(0,      h - 24, 24, 24, TFT_BLUE);   // bottom-left
    tft_fill_rect(w - 24, h - 24, 24, 24, TFT_YELLOW); // bottom-right

    tft_draw_string(40, 40,  "Top-left: RED",       TFT_RED,    TFT_BLACK, 2);
    tft_draw_string(40, 60,  "Top-right: GREEN",    TFT_GREEN,  TFT_BLACK, 2);
    tft_draw_string(40, 80,  "Bottom-left: BLUE",   TFT_BLUE,   TFT_BLACK, 2);
    tft_draw_string(40, 100, "Bottom-right: YELLOW", TFT_YELLOW, TFT_BLACK, 2);
    tft_printf(40, 140, TFT_WHITE, TFT_BLACK, 2, "Size: %d x %d", w, h);
    sleep_ms(4000);
}

static void text_test(void) {
    tft_fill_screen(TFT_BLACK);
    tft_draw_string(10, 10,  "Size 1: The quick brown fox 0123456789", TFT_WHITE, TFT_BLACK, 1);
    tft_draw_string(10, 30,  "Size 2: Buck 12.0V",  TFT_CYAN,    TFT_BLACK, 2);
    tft_draw_string(10, 60,  "Size 3: 5.00V",       TFT_YELLOW,  TFT_BLACK, 3);
    tft_draw_string(10, 100, "Size 4: 1.23A",       TFT_ORANGE,  TFT_BLACK, 4);
    tft_draw_string(10, 150, "!\"#$%&'()*+,-./:;<=>?@[\\]^_`{|}~", TFT_MAGENTA, TFT_BLACK, 2);
    tft_draw_string(10, 180, "abcdefghijklmnopqrstuvwxyz", TFT_GREEN, TFT_BLACK, 2);
    tft_draw_string(10, 200, "ABCDEFGHIJKLMNOPQRSTUVWXYZ", TFT_GREEN, TFT_BLACK, 2);
    sleep_ms(4000);
}

// Fake readings for now; later replace with adc_buf_average()
static void readout_loop(void) {
    tft_fill_screen(TFT_BLACK);
    tft_draw_string(10, 8, "BUCK CONVERTER", TFT_WHITE, TFT_BLACK, 3);
    tft_draw_hline(0, 38, tft_width(), TFT_GRAY);

    tft_draw_string(10,  50, "INPUT",  TFT_CYAN,   TFT_BLACK, 2);
    tft_draw_string(170, 50, "OUTPUT", TFT_YELLOW, TFT_BLACK, 2);
    tft_draw_vline(160, 45, 150, TFT_GRAY);

    float t = 0.0f;
    for (;;) {
        float vin  = 12.0f + 0.30f * sinf(t);
        float iin  = 0.45f + 0.05f * sinf(t * 1.7f);
        float vout = 5.00f + 0.02f * sinf(t * 3.1f);
        float iout = 1.00f + 0.10f * sinf(t * 1.7f);
        float pin  = vin * iin;
        float pout = vout * iout;
        float eff  = 100.0f * pout / pin;

        // Fixed-width formats (%6.2f) so new text fully covers the old text
        tft_printf(10,  80,  TFT_WHITE, TFT_BLACK, 2, "%6.2f V", vin);
        tft_printf(10,  110, TFT_WHITE, TFT_BLACK, 2, "%6.3f A", iin);
        tft_printf(10,  140, TFT_WHITE, TFT_BLACK, 2, "%6.2f W", pin);

        tft_printf(170, 80,  TFT_WHITE, TFT_BLACK, 2, "%6.2f V", vout);
        tft_printf(170, 110, TFT_WHITE, TFT_BLACK, 2, "%6.3f A", iout);
        tft_printf(170, 140, TFT_WHITE, TFT_BLACK, 2, "%6.2f W", pout);

        tft_printf(10, 205, TFT_GREEN, TFT_BLACK, 3, "EFF %5.1f %%", eff);

        t += 0.1f;
        sleep_ms(200);
    }
}

int main(void) {
    tft_init();
    color_test();
    orientation_test();
    text_test();
    readout_loop();   // never returns
}