#include <stdio.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "ff.h"
#include "buck_SD_logger.h"

#define SYNC_INTERVAL_MS 1000   // how often data is guaranteed saved to the card

static FATFS fs;
static FIL   file;
static bool  log_open = false;
static uint32_t last_sync_ms;
static char  file_name[16] = "";

bool sd_log_init(void) {
    if (f_mount(&fs, "", 1) != FR_OK)
        return false;

    // Find the first unused name: LOG000.CSV, LOG001.CSV, ...
    FRESULT fr = FR_EXIST;
    for (int n = 0; n < 1000; n++) {
        snprintf(file_name, sizeof file_name, "LOG%03d.CSV", n);
        fr = f_open(&file, file_name, FA_WRITE | FA_CREATE_NEW);
        if (fr != FR_EXIST) break;
    }
    if (fr != FR_OK) {
        file_name[0] = '\0';
        return false;
    }

    const char *header =
        "time_ms,state,target_V,setpoint_V,vin_V,iin_A,vout_V,iout_A,"
        "pin_W,pout_W,eff_pct,duty_pct,temp_C\r\n";
    UINT bw;
    f_write(&file, header, (UINT)strlen(header), &bw);
    f_sync(&file);

    log_open = true;
    last_sync_ms = to_ms_since_boot(get_absolute_time());
    return true;
}

bool sd_log_write(const log_record_t *rec) {
    if (!log_open) return false;

    float pin  = rec->vin  * rec->iin;
    float pout = rec->vout * rec->iout;

    // Leave a field empty when the value isn't meaningful
    char eff_s[12]  = "";
    char temp_s[12] = "";
    if (pin > 0.05f)          snprintf(eff_s,  sizeof eff_s,  "%.1f", 100.0f * pout / pin);
    if (!isnan(rec->temp_c))  snprintf(temp_s, sizeof temp_s, "%.2f", rec->temp_c);

    char line[160];
    int len = snprintf(line, sizeof line,
                       "%lu,%s,%.3f,%.3f,%.3f,%.4f,%.3f,%.4f,%.3f,%.3f,%s,%.1f,%s\r\n",
                       (unsigned long)rec->time_ms, rec->state,
                       rec->target_v, rec->setpoint_v,
                       rec->vin, rec->iin, rec->vout, rec->iout,
                       pin, pout, eff_s, rec->duty_pct, temp_s);

    UINT bw;
    if (f_write(&file, line, (UINT)len, &bw) != FR_OK || bw != (UINT)len)
        return false;

    // f_write buffers in RAM; f_sync pushes it to the card so a power loss
    // or card removal loses at most ~1 s of data
    if (rec->time_ms - last_sync_ms >= SYNC_INTERVAL_MS) {
        if (f_sync(&file) != FR_OK) return false;
        last_sync_ms = rec->time_ms;
    }
    return true;
}

const char *sd_log_name(void) {
    return file_name;
}

void sd_log_close(void) {
    if (log_open) {
        f_close(&file);
        log_open = false;
    }
    f_unmount("");
}