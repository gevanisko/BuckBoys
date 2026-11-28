#include <stdio.h>
#include <stdarg.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "pico/binary_info.h"
#include "hardware/i2c.h"

#define TMP75_ADDR 0b1001000
#define TMP75_REG_TEMP 0x00
#define GP_SCL 37
#define GP_SDA 36

void init_i2c()
{
    i2c_init(i2c0, 100000);
    gpio_set_function(GP_SCL, GPIO_FUNC_I2C);
    gpio_set_function(GP_SDA, GPIO_FUNC_I2C);
    gpio_disable_pulls(GP_SCL);
    gpio_disable_pulls(GP_SDA);

}

bool probe_address()
{
    int ret; 
    uint8_t rxdata;
    ret = i2c_read_blocking(i2c0, TMP75_ADDR, &rxdata, 1, false);
    if (ret == PICO_ERROR_GENERIC)
    {
        return true;
    } else if (ret == 1) {
        return false;
    } else
        return true;

}

bool get_temp(float *temp_c)
{
    if (probe_address())
        return false;                       // nothing at 0x48: don't try to write

    uint8_t reg = TMP75_REG_TEMP;
    uint8_t buf[2];

    if (i2c_write_timeout_us(i2c0, TMP75_ADDR, &reg, 1, true, 5000) != 1)
        return false;
    if (i2c_read_timeout_us(i2c0, TMP75_ADDR, buf, 2, false, 5000) != 2)
        return false;

    int16_t raw = (int16_t)((buf[0] << 8) | buf[1]) >> 4;
    *temp_c = raw * 0.0625f;
    return true;
}
