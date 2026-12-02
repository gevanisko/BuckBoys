// Programmable buck converter - main application
//
//   1. Startup: senses Vin, waits until it's in range
//   2. Keypad entry: user types the output voltage (3 * 3 # = 3.3 V)
//        0-9 = digits   * = decimal point   # = enter   C = clear
//        D   = cancel (only while the output is already running)
//   3. Run: closed-loop regulation, dashboard on the TFT, CSV log on the SD card
//        D   = type a new output voltage (output keeps running meanwhile)
//        A   = SD card: stop logging so it's safe to remove / start a new log
//   4. Faults (overcurrent, overvoltage, input lost, overtemperature) switch the
//      output off; press D to enter a voltage and restart.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "buck_adc.h"
#include "buck_pwm.h"
#include "keypad.h"
#include "tft.h"
#include "temp.h"
#include "buck_SD_logger.h"

#if NUM_BANK0_GPIOS <= 32
#error "Board is configured for RP2350A; this design needs RP2350B (GPIO 32+)"
#endif

// ---------------- Settings ----------------
#define BUCK_EN_PIN     33      // gate driver enable, active high

#define VOUT_MIN        1.0f    // lowest output voltage accepted
#define VOUT_MAX        5.0f    // Vout sense divider reads up to 5.5 V
#define MAX_RATIO       0.85f   // Vout must be <= 85 % of Vin (PWM max is 90 %)
#define VIN_MIN         4.0f    // won't start below this
#define VIN_MAX         13.0f   // Vin sense divider reads up to 13.3 V
#define VIN_LOST        3.5f    // shut down if Vin falls below this while running

#define IOUT_LIMIT      1.5f    // A (current sense reads up to 1.65 A)
#define VOUT_OV_MARGIN  1.0f    // fault if Vout > setpoint + this
#define VOUT_ABS_MAX    5.4f    // fault if Vout > this, whatever the setpoint
#define TEMP_LIMIT      80.0f   // °C

#define RAMP_V_PER_STEP 0.02f   // setpoint change per control step (~11 ms) = ~1.8 V/s

#define DISPLAY_MS      250     // screen + temperature update period
#define LOG_MS          100     // SD log: 10 rows per second

// Must match buck_pwm.c (used only to read back the duty for display/log)
#define PWM_PIN         40      // GPIO 40 = PWM slice 8, channel A
#define PWM_TOP         1500    // PWM_WRAP + 1

#define ENTRY_MAX       5       // max characters typed, e.g. "4.95"

// Current-sense gain calibration (per board): true current = reading x gain.
// Find it by comparing a multimeter in series with the LCD reading:
//   gain = meter / LCD   (e.g. Iout: 140 mA meter / 149 mA LCD = 0.94)
#define IIN_GAIN        1.000f  // not measured yet: compare Iin to a meter and update
#define IOUT_GAIN       0.940f  // board 2: 45/48 and 140/149 mA -> 0.94

// Voltage-sense gain calibration (per board): gain = meter / LCD.
// Measure with the meter AT THE BOARD's terminals, not the supply's display.
#define VIN_GAIN        1.000f  // e.g. meter 5.95 V / LCD 5.90 V = 1.0085
#define VOUT_GAIN       1.000f  // Vout already matches the meter

// Current-sense zero calibration (done at startup with the output off)
#define CAL_SAMPLES     32      // 32 captures x ~11 ms = ~0.35 s of averaging
#define CAL_MAX_OFFSET  0.10f   // A: a bigger "offset" means real current is flowing

// ---------------- State ----------------
typedef enum { OUT_OFF, OUT_RUNNING, OUT_FAULT } out_state_t;

static out_state_t out_state  = OUT_OFF;
static const char *fault_msg  = "";
static float target           = 0.0f;   // what the user entered
static float setpoint         = 0.0f;   // what the regulator uses (ramps to target)
static bool  in_regulation    = false;

static bool  entering         = true;   // true = keypad entry screen is showing
static char  entry[ENTRY_MAX + 1];
static int   entry_len        = 0;
static char  entry_error[32]  = "";

static adc_readings_t r;                // latest averaged readings
static float iin_offset       = 0.0f;   // A, subtracted from every Iin reading
static float iout_offset      = 0.0f;   // A, subtracted from every Iout reading
static bool  temp_ok          = false;
static float temp_c           = 0.0f;
typedef enum { SD_NONE, SD_LOGGING, SD_EJECTED } sd_state_t;
static sd_state_t sd_state    = SD_NONE;
static char  sd_msg[26]       = "";     // temporary SD message on screen
static uint32_t sd_msg_until  = 0;

// ---------------- Measurements ----------------
static void measure(void)
{
    adc_start_capture();
    while (!adc_capture_done()) { }      // ~11 ms
    adc_buf_average(&r);

    // Remove the current offsets found at startup, then correct each sensor's gain.
    // Everything else (display, efficiency, faults, SD log) uses these values.
    r.iin  = (r.iin  - iin_offset)  * IIN_GAIN;
    r.iout = (r.iout - iout_offset) * IOUT_GAIN;
    r.vin  *= VIN_GAIN;
    r.vout *= VOUT_GAIN;
}

// With the output OFF no real current flows, so whatever Iin/Iout read is
// the INA + ADC offset. Average it and subtract it from then on.
static void calibrate_current_zero(void)
{
    tft_fill_screen(TFT_BLACK);
    tft_draw_string(10, 10, "CURRENT ZERO CAL", TFT_WHITE, TFT_BLACK, 2);
    tft_draw_string(10, 40, "Output off, measuring...", TFT_GRAY, TFT_BLACK, 2);

    iin_offset  = 0.0f;
    iout_offset = 0.0f;

    float sum_in = 0.0f, sum_out = 0.0f;
    for (int i = 0; i < CAL_SAMPLES; i++) {
        measure();
        sum_in  += r.iin;
        sum_out += r.iout;
    }
    // measure() already applied the gain, so these are offsets in true amps
    float in_off  = sum_in  / CAL_SAMPLES;
    float out_off = sum_out / CAL_SAMPLES;

    // Only accept small offsets; a large value means current is really flowing
    if (fabsf(in_off) <= CAL_MAX_OFFSET) {
        iin_offset = in_off / IIN_GAIN;       // stored before-gain, like raw readings
        tft_printf(10, 80, TFT_GREEN, TFT_BLACK, 2, "Iin  offset %+6.1f mA", in_off * 1000.0f);
    } else {
        tft_printf(10, 80, TFT_ORANGE, TFT_BLACK, 2, "Iin  %+6.1f mA: NOT used", in_off * 1000.0f);
    }

    if (fabsf(out_off) <= CAL_MAX_OFFSET) {
        iout_offset = out_off / IOUT_GAIN;
        tft_printf(10, 105, TFT_GREEN, TFT_BLACK, 2, "Iout offset %+6.1f mA", out_off * 1000.0f);
    } else {
        tft_printf(10, 105, TFT_ORANGE, TFT_BLACK, 2, "Iout %+6.1f mA: NOT used", out_off * 1000.0f);
    }

    sleep_ms(2000);
}

static void update_temp(void)
{
    float t;
    temp_ok = get_temp(&t);
    if (temp_ok) temp_c = t;
}

// Duty cycle the PWM hardware is actually using, in percent
static float read_duty_percent(void)
{
    uint slice = pwm_gpio_to_slice_num(PWM_PIN);
    uint32_t cc = pwm_hw->slice[slice].cc;          // A level in bits 0-15, B in 16-31
    uint16_t level = (pwm_gpio_to_channel(PWM_PIN) == PWM_CHAN_A)
                     ? (uint16_t)(cc & 0xFFFF) : (uint16_t)(cc >> 16);
    return 100.0f * level / PWM_TOP;
}

// Highest output voltage allowed with the present input voltage
static float max_setpoint(float vin)
{
    return fminf(VOUT_MAX, MAX_RATIO * vin);
}

static uint32_t now_ms(void)
{
    return to_ms_since_boot(get_absolute_time());
}

// ---------------- SD card ----------------
#define SD_MSG_MS 3000          // how long SD messages stay on screen

static bool sd_logging(void)
{
    return sd_state == SD_LOGGING;
}

static const char *sd_label(void)
{
    switch (sd_state) {
        case SD_LOGGING: return "OK";
        case SD_EJECTED: return "EJ";   // ejected: safe to remove
        default:         return "--";
    }
}

static uint16_t sd_color(void)
{
    if (sd_state == SD_LOGGING) return TFT_GREEN;
    if (sd_state == SD_EJECTED) return TFT_CYAN;
    return TFT_GRAY;
}

static void show_sd_msg(const char *msg)
{
    snprintf(sd_msg, sizeof sd_msg, "%s", msg);
    sd_msg_until = now_ms() + SD_MSG_MS;
}

static bool sd_msg_active(void)
{
    return (int32_t)(sd_msg_until - now_ms()) > 0;
}

// A key: stop logging (safe to remove) or start a new log file
static void sd_toggle(void)
{
    if (sd_state == SD_LOGGING) {
        sd_log_close();                  // writes everything and closes the file
        sd_state = SD_EJECTED;
        show_sd_msg("SD: safe to remove");
    } else {
        // takes up to ~1 s if no card is inserted; the output keeps its last duty
        if (sd_log_init()) {
            sd_state = SD_LOGGING;
            char msg[26];
            snprintf(msg, sizeof msg, "SD: logging %s", sd_log_name());
            show_sd_msg(msg);
        } else {
            sd_state = SD_NONE;
            show_sd_msg("SD: no card found");
        }
    }
}

// ---------------- Output control ----------------
static void output_off(void)
{
    buck_disable();
    gpio_put(BUCK_EN_PIN, 0);
    in_regulation = false;
}

static void output_fault(const char *msg)
{
    output_off();
    out_state = OUT_FAULT;
    fault_msg = msg;
}

static void output_start(void)
{
    buck_pwm_init();                     // re-arm PWM at 0 % (buck_disable stops it)
    gpio_put(BUCK_EN_PIN, 1);
    sleep_ms(10);                        // let the gate driver wake up
    setpoint = target;
    buck_soft_start(r.vin, setpoint);    // ramp duty 0 -> Vout/Vin
    out_state = OUT_RUNNING;
}

// One regulation step; called after every measurement
static void control_step(void)
{
    if (out_state != OUT_RUNNING) return;

    if (r.iout > IOUT_LIMIT)                    { output_fault("OVERCURRENT"); return; }
    if (r.vout > setpoint + VOUT_OV_MARGIN ||
        r.vout > VOUT_ABS_MAX)                  { output_fault("OVERVOLTAGE"); return; }
    if (r.vin < VIN_LOST)                       { output_fault("INPUT LOST");  return; }

    // Move the setpoint gradually toward a new target (no output jumps)
    if (setpoint < target)      setpoint = fminf(setpoint + RAMP_V_PER_STEP, target);
    else if (setpoint > target) setpoint = fmaxf(setpoint - RAMP_V_PER_STEP, target);

    bool ok = buck_regulate(r.vin, setpoint, r.vout);
    in_regulation = ok && (setpoint == target);
}

// ---------------- Entry screen ----------------
static void draw_entry_field(void)
{
    char shown[ENTRY_MAX + 2];
    snprintf(shown, sizeof shown, "%s%s", entry, (entry_len < ENTRY_MAX) ? "_" : "");
    tft_printf(10, 84, TFT_YELLOW, TFT_BLACK, 5, "%-6s V", shown);

    tft_printf(10, 132, TFT_RED, TFT_BLACK, 2, "%-25s", entry_error);
}

// Live values on the entry screen (refreshed every DISPLAY_MS)
static void draw_entry_live(void)
{
    tft_printf(10, 36, TFT_WHITE, TFT_BLACK, 2, "Vin %5.2f V  Max %4.2f V ",
               r.vin, max_setpoint(r.vin));

    if (out_state == OUT_RUNNING)
        tft_printf(10, 58, TFT_GREEN, TFT_BLACK, 2, "Output ON  %5.2f V      ", r.vout);
    else if (out_state == OUT_FAULT)
        tft_printf(10, 58, TFT_RED, TFT_BLACK, 2, "FAULT: %-18s", fault_msg);
    else
        tft_printf(10, 58, TFT_GRAY, TFT_BLACK, 2, "%-25s", "Output OFF");

    if (sd_msg_active())
        tft_printf(10, 220, TFT_CYAN, TFT_BLACK, 2, "%-25s", sd_msg);
    else if (temp_ok)
        tft_printf(10, 220, TFT_GRAY, TFT_BLACK, 2, "Temp %5.1f C   SD %-6s", temp_c, sd_label());
    else
        tft_printf(10, 220, TFT_GRAY, TFT_BLACK, 2, "Temp   --     SD %-6s", sd_label());
}

static void draw_entry_screen(void)
{
    tft_fill_screen(TFT_BLACK);
    tft_draw_string(10, 6, "SET OUTPUT VOLTAGE", TFT_WHITE, TFT_BLACK, 2);
    tft_draw_hline(0, 28, tft_width(), TFT_GRAY);

    tft_draw_string(10, 158, "0-9 digits   * = .", TFT_GRAY, TFT_BLACK, 2);
    tft_draw_string(10, 178, "# = enter    C = clear", TFT_GRAY, TFT_BLACK, 2);
    if (out_state == OUT_RUNNING)
        tft_draw_string(10, 198, "D = cancel   A = SD", TFT_GRAY, TFT_BLACK, 2);
    else
        tft_draw_string(10, 198, "A = SD eject/start", TFT_GRAY, TFT_BLACK, 2);

    draw_entry_field();
    draw_entry_live();
}

// ---------------- Dashboard ----------------
static void draw_dashboard_layout(void)
{
    tft_fill_screen(TFT_BLACK);
    tft_draw_string(10, 4, "BUCK", TFT_WHITE, TFT_BLACK, 3);
    tft_draw_string(10, 34, "D = new V   A = SD", TFT_GRAY, TFT_BLACK, 2);
    tft_draw_hline(0, 54, tft_width(), TFT_GRAY);

    tft_draw_string(10,  62, "INPUT",  TFT_CYAN,   TFT_BLACK, 2);
    tft_draw_string(170, 62, "OUTPUT", TFT_YELLOW, TFT_BLACK, 2);
    tft_draw_vline(160, 58, 100, TFT_GRAY);
    tft_draw_hline(0, 160, tft_width(), TFT_GRAY);
}

static uint16_t temp_color(float t)
{
    if (t < 50.0f) return TFT_GREEN;
    if (t < 65.0f) return TFT_YELLOW;
    return TFT_RED;
}

static void draw_dashboard_values(void)
{
    float pin  = r.vin  * r.iin;
    float pout = r.vout * r.iout;
    float duty = read_duty_percent();

    // Header: setpoint and SD status
    tft_printf(100, 10, TFT_WHITE, TFT_BLACK, 2, "SET %4.2fV", target);
    tft_printf(240, 10, sd_color(), TFT_BLACK, 2, "SD %s", sd_label());

    // Input / output columns
    tft_printf(10,  85,  TFT_WHITE, TFT_BLACK, 2, "%6.2f V", r.vin);
    tft_printf(10,  110, TFT_WHITE, TFT_BLACK, 2, "%6.3f A", r.iin);
    tft_printf(10,  135, TFT_WHITE, TFT_BLACK, 2, "%6.2f W", pin);

    tft_printf(170, 85,  TFT_WHITE, TFT_BLACK, 2, "%6.2f V", r.vout);
    tft_printf(170, 110, TFT_WHITE, TFT_BLACK, 2, "%6.3f A", r.iout);
    tft_printf(170, 135, TFT_WHITE, TFT_BLACK, 2, "%6.2f W", pout);

    // Efficiency (meaningless with almost no input power)
    if (pin > 0.05f)
        tft_printf(10, 166, TFT_GREEN, TFT_BLACK, 3, "EFF %5.1f %%", 100.0f * pout / pin);
    else
        tft_draw_string(10, 166, "EFF   --    ", TFT_GREEN, TFT_BLACK, 3);

    // Duty and temperature
    tft_printf(10, 196, TFT_WHITE, TFT_BLACK, 2, "Duty %5.1f%%", duty);
    if (temp_ok)
        tft_printf(170, 196, temp_color(temp_c), TFT_BLACK, 2, "%5.1f C   ", temp_c);
    else
        tft_draw_string(170, 196, "Temp --   ", TFT_GRAY, TFT_BLACK, 2);

    // Status line
    if (out_state == OUT_FAULT) {
        char msg[32];
        snprintf(msg, sizeof msg, "FAULT: %s (D)", fault_msg);
        tft_printf(10, 220, TFT_RED, TFT_BLACK, 2, "%-25s", msg);
    } else if (sd_msg_active()) {
        tft_printf(10, 220, TFT_CYAN, TFT_BLACK, 2, "%-25s", sd_msg);
    } else if (out_state == OUT_OFF) {
        tft_printf(10, 220, TFT_GRAY, TFT_BLACK, 2, "%-25s", "OUTPUT OFF");
    } else if (setpoint != target) {
        tft_printf(10, 220, TFT_YELLOW, TFT_BLACK, 2, "%-25s", "Ramping...");
    } else if (duty >= 89.9f) {
        tft_printf(10, 220, TFT_ORANGE, TFT_BLACK, 2, "%-25s", "DROPOUT: Vin too low");
    } else if (in_regulation) {
        tft_printf(10, 220, TFT_GREEN, TFT_BLACK, 2, "%-25s", "IN REGULATION");
    } else {
        tft_printf(10, 220, TFT_YELLOW, TFT_BLACK, 2, "%-25s", "Adjusting...");
    }
}

// ---------------- Keypad ----------------
static void start_entry(void)
{
    entering = true;
    entry_len = 0;
    entry[0] = '\0';
    entry_error[0] = '\0';
    draw_entry_screen();
}

static void leave_entry(void)
{
    entering = false;
    draw_dashboard_layout();
    draw_dashboard_values();
}

static void submit_entry(void)
{
    if (entry_len == 0) {
        snprintf(entry_error, sizeof entry_error, "Type a voltage first");
        return;
    }

    float v    = strtof(entry, NULL);
    float vmax = max_setpoint(r.vin);

    if (r.vin < VIN_MIN || r.vin > VIN_MAX) {
        snprintf(entry_error, sizeof entry_error, "Vin out of range");
    } else if (v < VOUT_MIN || v > vmax) {
        snprintf(entry_error, sizeof entry_error, "Must be %.1f - %.2f V", VOUT_MIN, vmax);
    } else {
        target = v;
        if (out_state != OUT_RUNNING)
            output_start();              // first start, or restart after a fault
        // already running: control_step() ramps the setpoint to the new target
        leave_entry();
        return;
    }

    // invalid: clear what was typed and show the error
    entry_len = 0;
    entry[0] = '\0';
}

static void handle_key(char key)
{
    if (key == 'A') {                    // SD eject / restart, on either screen
        sd_toggle();
        if (entering) draw_entry_live();
        else          draw_dashboard_values();
        return;
    }

    if (!entering) {                     // dashboard: only D does something
        if (key == 'D') start_entry();
        return;
    }

    entry_error[0] = '\0';

    if (key >= '0' && key <= '9') {
        if (entry_len < ENTRY_MAX) {
            entry[entry_len++] = key;
            entry[entry_len] = '\0';
        }
    } else if (key == '*') {             // decimal point, only one allowed
        if (entry_len < ENTRY_MAX && strchr(entry, '.') == NULL) {
            entry[entry_len++] = '.';
            entry[entry_len] = '\0';
        }
    } else if (key == 'C') {             // clear
        entry_len = 0;
        entry[0] = '\0';
    } else if (key == 'D') {             // cancel if running, otherwise clear
        if (out_state == OUT_RUNNING) {
            leave_entry();
            return;
        }
        entry_len = 0;
        entry[0] = '\0';
    } else if (key == '#') {
        submit_entry();
        if (!entering) return;           // accepted: dashboard is showing now
    }

    draw_entry_field();
}

// ---------------- Logging ----------------
static void log_row(void)
{
    if (!sd_logging()) return;

    log_record_t rec = {
        .time_ms    = now_ms(),
        .state      = (out_state == OUT_RUNNING) ? "RUN" :
                      (out_state == OUT_FAULT)   ? "FAULT" : "OFF",
        .target_v   = target,
        .setpoint_v = (out_state == OUT_RUNNING) ? setpoint : 0.0f,
        .vin  = r.vin,  .iin  = r.iin,
        .vout = r.vout, .iout = r.iout,
        .duty_pct   = read_duty_percent(),
        .temp_c     = temp_ok ? temp_c : NAN,
    };

    if (!sd_log_write(&rec)) {
        sd_log_close();                  // card removed or full: stop trying
        sd_state = SD_NONE;
        show_sd_msg("SD: write failed");
    }
}

// ---------------- Main ----------------
int main(void)
{
    // Output OFF before anything else
    gpio_init(BUCK_EN_PIN);
    gpio_set_dir(BUCK_EN_PIN, GPIO_OUT);
    gpio_put(BUCK_EN_PIN, 0);

    tft_init();
    tft_draw_string(10, 10, "Starting...", TFT_WHITE, TFT_BLACK, 2);

    init_adc();
    init_i2c();
    buck_pwm_init();                     // PWM at 0 %
    keypad_init_pins();
    keypad_init_timer();
    sd_state = sd_log_init() ? SD_LOGGING : SD_NONE;

    if (sd_logging())
        tft_printf(10, 40, TFT_GREEN, TFT_BLACK, 2, "SD: logging to %s", sd_log_name());
    else
        tft_draw_string(10, 40, "SD: no card", TFT_ORANGE, TFT_BLACK, 2);
    update_temp();
    tft_draw_string(10, 64, temp_ok ? "Temp sensor: OK" : "Temp sensor: not found",
                    temp_ok ? TFT_GREEN : TFT_ORANGE, TFT_BLACK, 2);
    sleep_ms(1500);

    // 1. Wait for a valid input voltage
    measure();
    if (r.vin < VIN_MIN || r.vin > VIN_MAX) {
        tft_fill_screen(TFT_BLACK);
        tft_draw_string(10, 10, "WAITING FOR INPUT", TFT_ORANGE, TFT_BLACK, 2);
        tft_printf(10, 40, TFT_GRAY, TFT_BLACK, 2, "Need %.1f - %.1f V", VIN_MIN, VIN_MAX);
        tft_draw_string(10, 140, "All channels:", TFT_GRAY, TFT_BLACK, 2);
        while (r.vin < VIN_MIN || r.vin > VIN_MAX) {
            tft_printf(10, 70, TFT_WHITE, TFT_BLACK, 4, "Vin %5.2f V", r.vin);
            // Voltage actually at the Vin ADC pin (divider 100k/33k -> x 33/133)
            tft_printf(10, 110, TFT_GRAY, TFT_BLACK, 2, "Vin ADC pin %5.3f V", r.vin * (33.0f / 133.0f));
            tft_printf(10, 165, TFT_WHITE, TFT_BLACK, 2, "Iin %6.3f A  Iout %6.3f A", r.iin, r.iout);
            tft_printf(10, 190, TFT_WHITE, TFT_BLACK, 2, "Vout %5.2f V", r.vout);
            sleep_ms(DISPLAY_MS);
            measure();
        }
    }

    // 2. Zero the current sensors while the output is still off
    calibrate_current_zero();

    // 3. Ask for the output voltage
    start_entry();

    // 4. Run forever: measure -> keys -> regulate -> display -> log
    uint32_t next_draw = now_ms();
    uint32_t next_log  = now_ms();

    for (;;) {
        measure();

        while (key_available()) {
            uint16_t ev = key_pop();
            if (ev & 0x100)                  // presses only
                handle_key((char)(ev & 0xFF));
        }

        control_step();

        uint32_t now = now_ms();

        if ((int32_t)(now - next_draw) >= 0) {
            update_temp();                   // I2C only here, keeps the control loop fast
            if (out_state == OUT_RUNNING && temp_ok && temp_c > TEMP_LIMIT)
                output_fault("OVERTEMP");

            if (entering) draw_entry_live();
            else          draw_dashboard_values();
            next_draw = now + DISPLAY_MS;
        }

        if ((int32_t)(now - next_log) >= 0) {
            log_row();
            next_log += LOG_MS;
            if ((int32_t)(now - next_log) >= 0)  // fell behind (e.g. slow SD write)
                next_log = now + LOG_MS;
        }
    }
}