#ifndef AMR_I2C_H
#define AMR_I2C_H

#include <stdbool.h>
#include <stdint.h>

bool amr_i2c_init(void);
bool amr_i2c_read(uint8_t address, uint8_t reg, uint8_t *data, uint16_t size);
bool amr_i2c_write(uint8_t address, uint8_t reg, uint8_t *data, uint16_t size);

#endif
