#ifndef BUCK_SD_LOGGER_H
#define BUCK_SD_LOGGER_H

#include <stdbool.h>
#include <stdint.h>

// One row of the CSV log
typedef struct {
    uint32_t    time_ms;     // ms since power-up
    const char *state;       // "OFF", "RUN", "FAULT"
    float       target_v;    // voltage the user entered
    float       setpoint_v;  // voltage the regulator is using (ramps toward target)
    float       vin, iin;    // V, A
    float       vout, iout;  // V, A
    float       duty_pct;    // PWM duty cycle, %
    float       temp_c;      // board temperature, °C (NAN if the sensor isn't available)
} log_record_t;

// Mount the SD card, create the next free LOGnnn.CSV, and write the header row.
bool sd_log_init(void);

// Append one row. Saves to the card (f_sync) about once a second.
bool sd_log_write(const log_record_t *rec);

// Name of the file being written, e.g. "LOG003.CSV" ("" if none).
const char *sd_log_name(void);

// Finish the file. Call before removing the card to keep every row.
void sd_log_close(void);

#endif