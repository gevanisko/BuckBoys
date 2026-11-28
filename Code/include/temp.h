#ifndef TEMP_H
#define TEMP_H

#include <stdbool.h>

#define TMP75_ADDR 0b1001000   // 0x48: A2 = A1 = A0 = GND

// Set up I2C0 on GPIO 36 (SDA) / 37 (SCL).
void init_i2c(void);

// NOTE: returns true when the sensor is NOT found (false = sensor present).
bool probe_address(void);

// Read the temperature in °C. Returns false if the sensor didn't respond.
bool get_temp(float *temp_c);

#endif