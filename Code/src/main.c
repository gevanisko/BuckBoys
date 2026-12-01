// Buck converter test: 6.0 V in -> 3.3 V out, with efficiency and board
// temperature on the TFT. Use as src/main.c temporarily.
// Needs: your ADC file + adc_sense.h, buck_pwm.c/.h, tft.c/.h, your TMP75 file + tmp75.h
//
// Sequence:
//   1. GPIO 33 (enable) held LOW, PWM at 0 %
//   2. Wait until Vin reads 5.4-6.6 V
//   3. Drive GPIO 33 HIGH, soft-start the duty up to Vout/Vin (~55 %)
//   4. Closed-loop regulation to 3.3 V, display updated 4x per second
//   5. Any fault (overcurrent, overvoltage, Vin lost, overtemperature)
//      -> PWM off, GPIO 33 LOW, stop

#include <math.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "buck_adc.h"
#include "buck_pwm.h"
#include "tft.h"
#include "temp.h"

#if NUM_BANK0_GPIOS <= 32
#error "Board is configured for RP2350A; GPIO 33, ADC on 42-45 and I2C on 36/37 need RP2350B"
#endif

// ---------------- Test settings ----------------
#define BUCK_EN_PIN   33
#define D_VOUT        3.3f    // target output voltage
#define VIN_MIN       5.4f    // 6.0 V -10 %: won't start outside this range
#define VIN_MAX       6.6f    // 6.0 V +10 %
#define VIN_LOST      4.5f    // shut down if Vin sags below this while running
#define VOUT_OV       4.0f    // shut down if Vout goes above this
#define IOUT_LIMIT    1.5f    // A (current sense reads up to 1.65 A)
#define TEMP_LIMIT    80.0f   // °C: shut down if the board gets hotter than this
#define CLOSED_LOOP   1       // 1 = regulate to 3.3 V, 0 = fixed duty (Vout/Vin) only

#define DISPLAY_MS    250     // display + temperature update period

// Must match buck_pwm.c (used only to read back the duty for the display)
#define PWM_PIN       40      // GPIO 40 = PWM slice 8, channel A
#define PWM_TOP       1500    // PWM_WRAP + 1

// Latest temperature (read every DISPLAY_MS, not every control step)
static bool  temp_ok = false;
static float temp_c  = 0.0f;

// ---------------- Helpers ----------------
static void measure(adc_readings_t *r)
{
    adc_start_capture();
    while (!adc_capture_done()) { }      // ~11 ms
    adc_buf_average(r);
}

static void update_temp(void)
{
    float t;
    temp_ok = get_temp(&t);
    if (temp_ok) temp_c = t;
}

// Read the duty cycle the PWM hardware is actually using, in percent
static float read_duty_percent(void)
{
    uint slice = pwm_gpio_to_slice_num(PWM_PIN);
    uint32_t cc = pwm_hw->slice[slice].cc;          // A level in bits 0-15, B in 16-31
    uint16_t level = (pwm_gpio_to_channel(PWM_PIN) == PWM_CHAN_A)
                     ? (uint16_t)(cc & 0xFFFF) : (uint16_t)(cc >> 16);
    return 100.0f * level / PWM_TOP;
}

static uint16_t temp_color(float t)
{
    if (t < 50.0f) return TFT_GREEN;
    if (t < 65.0f) return TFT_YELLOW;
    return TFT_RED;
}

static void set_status(const char *msg, uint16_t color)
{
    tft_printf(10, 220, color, TFT_BLACK, 2, "%-25s", msg);   // padded to erase old text
}

static void draw_layout(void)
{
    tft_fill_screen(TFT_BLACK);
    tft_draw_string(10, 4, "BUCK TEST", TFT_WHITE, TFT_BLACK, 3);
    tft_printf(10, 34, TFT_GRAY, TFT_BLACK, 2, "6.0V -> %.1fV  %s",
               D_VOUT, CLOSED_LOOP ? "closed" : "open");
    tft_draw_hline(0, 54, tft_width(), TFT_GRAY);

    tft_draw_string(10,  62, "INPUT",  TFT_CYAN,   TFT_BLACK, 2);
    tft_draw_string(170, 62, "OUTPUT", TFT_YELLOW, TFT_BLACK, 2);
    tft_draw_vline(160, 58, 100, TFT_GRAY);
    tft_draw_hline(0, 160, tft_width(), TFT_GRAY);
}

static void draw_readings(const adc_readings_t *r)
{
    float pin  = r->vin  * r->iin;
    float pout = r->vout * r->iout;

    // Input / output columns
    tft_printf(10,  85,  TFT_WHITE, TFT_BLACK, 2, "%6.2f V", r->vin);
    tft_printf(10,  110, TFT_WHITE, TFT_BLACK, 2, "%6.3f A", r->iin);
    tft_printf(10,  135, TFT_WHITE, TFT_BLACK, 2, "%6.2f W", pin);

    tft_printf(170, 85,  TFT_WHITE, TFT_BLACK, 2, "%6.2f V", r->vout);
    tft_printf(170, 110, TFT_WHITE, TFT_BLACK, 2, "%6.3f A", r->iout);
    tft_printf(170, 135, TFT_WHITE, TFT_BLACK, 2, "%6.2f W", pout);

    // Efficiency = Pout / Pin, large. Meaningless with almost no input power.
    if (pin > 0.05f) {
        float eff = 100.0f * pout / pin;
        tft_printf(10, 166, TFT_GREEN, TFT_BLACK, 3, "EFF %5.1f %%", eff);
    } else {
        tft_draw_string(10, 166, "EFF   --    ", TFT_GREEN, TFT_BLACK, 3);
    }

    // Duty and board temperature
    tft_printf(10, 196, TFT_WHITE, TFT_BLACK, 2, "Duty %5.1f%%", read_duty_percent());
    if (temp_ok)
        tft_printf(170, 196, temp_color(temp_c), TFT_BLACK, 2, "%5.1f C   ", temp_c);
    else
        tft_draw_string(170, 196, "Temp --   ", TFT_GRAY, TFT_BLACK, 2);
}

// Turn everything off, show why, and stop here
static void fault(const char *msg, const adc_readings_t *r)
{
    buck_disable();
    gpio_put(BUCK_EN_PIN, 0);
    draw_readings(r);                    // readings at the moment of the fault
    set_status(msg, TFT_RED);
    while (true) tight_loop_contents();
}

// ---------------- Test ----------------
int main(void)
{
    // 1. Converter OFF before anything else
    gpio_init(BUCK_EN_PIN);
    gpio_set_dir(BUCK_EN_PIN, GPIO_OUT);
    gpio_put(BUCK_EN_PIN, 0);

    tft_init();
    init_adc();
    init_i2c();
    buck_pwm_init();                     // PWM running at 0 % duty

    draw_layout();
    adc_readings_t r;

    // 2. Wait for a valid input voltage
    set_status("Checking Vin...", TFT_WHITE);
    while (true) {
        measure(&r);
        update_temp();
        draw_readings(&r);
        if (r.vin >= VIN_MIN && r.vin <= VIN_MAX) break;
        set_status("Vin out of range", TFT_ORANGE);
        sleep_ms(DISPLAY_MS);
    }

    // 3. Enable and soft-start
    set_status("Enabling...", TFT_WHITE);
    gpio_put(BUCK_EN_PIN, 1);
    sleep_ms(10);                        // let the gate driver wake up
    buck_soft_start(r.vin, D_VOUT);      // ramps 0 -> ~55 % over ~13 ms

    // 4. Run
    uint32_t next_draw = to_ms_since_boot(get_absolute_time());
    while (true) {
        measure(&r);

        if (r.iout > IOUT_LIMIT) fault("FAULT: overcurrent", &r);
        if (r.vout > VOUT_OV)    fault("FAULT: overvoltage", &r);
        if (r.vin  < VIN_LOST)   fault("FAULT: Vin lost", &r);

#if CLOSED_LOOP
        bool ok = buck_regulate(r.vin, D_VOUT, r.vout);
#else
        bool ok = fabsf(r.vout - D_VOUT) <= 0.1f;
#endif

        uint32_t now = to_ms_since_boot(get_absolute_time());
        if ((int32_t)(now - next_draw) >= 0) {
            update_temp();               // I2C read only here, keeps the control loop fast
            if (temp_ok && temp_c > TEMP_LIMIT) fault("FAULT: overtemperature", &r);

            draw_readings(&r);
            if (ok) set_status("IN REGULATION", TFT_GREEN);
            else    set_status("Adjusting...", TFT_YELLOW);
            next_draw = now + DISPLAY_MS;
        }
    }
}