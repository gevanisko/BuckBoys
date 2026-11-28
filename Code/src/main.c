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


// TMP75C temperature sensor test, shown on the TFT. Use as src/main.c temporarily.
//   - At startup: scans the I2C bus and lists every address that answers
//   - Then: live temperature twice a second, with min/max and error count
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "tft.h"
#include "temp.h"

#if NUM_BANK0_GPIOS <= 32
#error "Board is configured for RP2350A; I2C on GPIO 36/37 needs RP2350B"
#endif

// Show which addresses respond. The TMP75C should appear at 0x48.
static void bus_scan_screen(void)
{
    tft_fill_screen(TFT_BLACK);
    tft_draw_string(10, 8, "I2C BUS SCAN", TFT_WHITE, TFT_BLACK, 3);
    tft_draw_hline(0, 38, tft_width(), TFT_GRAY);

    int found = 0;
    int x = 10, y = 50;
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {   // skip reserved addresses
        uint8_t rx;
        if (i2c_read_timeout_us(i2c0, addr, &rx, 1, false, 5000) == 1) {
            uint16_t color = (addr == TMP75_ADDR) ? TFT_GREEN : TFT_YELLOW;
            tft_printf(x, y, color, TFT_BLACK, 2, "0x%02X", addr);
            found++;
            x += 70;
            if (x > tft_width() - 70) { x = 10; y += 24; }
        }
    }

    bool tmp75_missing = probe_address();   // true = NOT found

    if (found == 0) {
        tft_draw_string(10, 50,  "No devices found", TFT_RED, TFT_BLACK, 2);
        tft_draw_string(10, 80,  "Check SDA/SCL, pull-ups,", TFT_WHITE, TFT_BLACK, 2);
        tft_draw_string(10, 100, "sensor power", TFT_WHITE, TFT_BLACK, 2);
    } else if (tmp75_missing) {
        tft_draw_string(10, 180, "TMP75C NOT at 0x48", TFT_RED, TFT_BLACK, 2);
        tft_draw_string(10, 200, "Check A0-A2 pins", TFT_WHITE, TFT_BLACK, 2);
    } else {
        tft_draw_string(10, 200, "TMP75C found at 0x48", TFT_GREEN, TFT_BLACK, 2);
    }
    sleep_ms(3000);
}

static uint16_t temp_color(float t)
{
    if (t < 40.0f) return TFT_GREEN;
    if (t < 60.0f) return TFT_YELLOW;
    if (t < 80.0f) return TFT_ORANGE;
    return TFT_RED;
}

int main(void)
{
    tft_init();
    init_i2c();
    bus_scan_screen();

    tft_fill_screen(TFT_BLACK);
    tft_draw_string(10, 8, "TEMPERATURE", TFT_WHITE, TFT_BLACK, 3);
    tft_draw_hline(0, 38, tft_width(), TFT_GRAY);

    float t_min = 1000.0f, t_max = -1000.0f;
    uint32_t reads = 0, errors = 0;

    for (;;) {
        float t;

        if (get_temp(&t)) {
            reads++;
            if (t < t_min) t_min = t;
            if (t > t_max) t_max = t;

            // Big reading; fixed width so it overwrites the old one cleanly
            tft_printf(10, 60, temp_color(t), TFT_BLACK, 6, "%6.2f", t);
            tft_draw_string(232, 60, "C", temp_color(t), TFT_BLACK, 4);

            tft_printf(10, 140, TFT_CYAN, TFT_BLACK, 2, "Min %6.2f C", t_min);
            tft_printf(10, 165, TFT_CYAN, TFT_BLACK, 2, "Max %6.2f C", t_max);
        } else {
            errors++;
            tft_draw_string(10, 60, "  ERR ", TFT_RED, TFT_BLACK, 6);
        }

        tft_printf(10, 215, TFT_GRAY, TFT_BLACK, 2, "Reads %lu  Errors %lu",
                   (unsigned long)reads, (unsigned long)errors);

        sleep_ms(500);
    }
}
