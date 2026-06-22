#include "t9602.h"
#include <math.h>

bool T9602_Read(I2C_HandleTypeDef *hi2c, T9602Data_t *data)
{
    uint8_t raw[4];
    uint16_t raw_hum;
    uint16_t raw_temp;
    float humidity;
    float temperature;

    if (HAL_I2C_Master_Receive(hi2c, T9602_I2C_ADDR, raw, 4U, 100U) != HAL_OK) {
        data->valid = false;
        return false;
    }

    if ((raw[0] & 0xC0U) != 0x00U) {
        data->valid = false;
        return false;
    }

    raw_hum = (uint16_t)(((uint16_t)(raw[0] & 0x3FU) << 8) | raw[1]);
    raw_temp = (uint16_t)(((uint16_t)raw[2] << 8) | raw[3]);
    raw_temp >>= 2;

    humidity = ((float)raw_hum / 16383.0f) * 100.0f;
    temperature = (((float)raw_temp / 16383.0f) * 165.0f) - 40.0f;

    if (humidity < 0.0f) {
        humidity = 0.0f;
    }
    if (humidity > 100.0f) {
        humidity = 100.0f;
    }

    data->humidity = (uint8_t)lroundf(humidity);
    data->temp_air_x10 = (int16_t)lroundf(temperature * 10.0f);
    data->valid = true;
    data->last_update_ms = HAL_GetTick();
    return true;
}
