#ifndef BLOCK4_SENSOR_I2C_H
#define BLOCK4_SENSOR_I2C_H

#include <stdbool.h>
#include <stdint.h>

bool sensor_i2c_init(void);
bool sensor_i2c_read(uint8_t address, uint8_t reg, uint8_t *data, uint16_t size);
bool sensor_i2c_write(uint8_t address, uint8_t reg, uint8_t *data, uint16_t size);
void sensor_i2c_lock_timing(uint16_t *wait_us, uint16_t *hold_us);

#endif
