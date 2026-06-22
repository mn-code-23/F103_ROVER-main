#ifndef T9602_H
#define T9602_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define T9602_I2C_ADDR  (0x28U << 1)

typedef struct {
    bool valid;
    int16_t temp_air_x10;
    uint8_t humidity;
    uint32_t last_update_ms;
} T9602Data_t;

bool T9602_Read(I2C_HandleTypeDef *hi2c, T9602Data_t *data);

#endif /* T9602_H */
