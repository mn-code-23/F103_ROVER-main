#include "Max31855.h"
#include "app_config.h"
#include <math.h>

extern SPI_HandleTypeDef hspi1;

static bool initialized = false;
static uint8_t faultMask = MAX31855_FAULT_ALL;
#if APP_MAX31855_SOFT_SPI
static void max31855_softDelay(void);
#endif

bool max31855_begin(void)
{
    initialized = true;
    return initialized;
}

uint32_t max31855_spiRead32(void)
{
    uint32_t d = 0U;

#if APP_MAX31855_SOFT_SPI
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
    max31855_softDelay();

    for (uint8_t i = 0U; i < 32U; i++) {
        d <<= 1;
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
        max31855_softDelay();
        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6) == GPIO_PIN_SET) {
            d |= 1U;
        }
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
        max31855_softDelay();
    }

    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
    return d;
#else
    uint8_t tx[4] = {0xFFU, 0xFFU, 0xFFU, 0xFFU};
    uint8_t rx[4] = {0U, 0U, 0U, 0U};

    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
    for (volatile uint16_t i = 0U; i < 80U; i++) {
        __NOP();
    }

    if (HAL_SPI_TransmitReceive(&hspi1, tx, rx, 4U,
                                MAX31855_SPI_TIMEOUT_MS) == HAL_OK) {
        d = ((uint32_t)rx[0] << 24)
          | ((uint32_t)rx[1] << 16)
          | ((uint32_t)rx[2] << 8)
          | (uint32_t)rx[3];
    }

    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
    return d;
#endif
}

#if APP_MAX31855_SOFT_SPI
static void max31855_softDelay(void)
{
    for (volatile uint8_t i = 0U; i < 20U; i++) {
        __NOP();
    }
}
#endif

double max31855_readInternal(void)
{
    uint32_t v = max31855_spiRead32();
    float internal;

    v >>= 4;
    internal = (float)(v & 0x7FFU);
    if ((v & 0x800U) != 0U) {
        int16_t tmp = (int16_t)(0xF800U | (v & 0x7FFU));
        internal = (float)tmp;
    }

    internal *= 0.0625f;
    return (double)internal;
}

double max31855_readCelsius(void)
{
    int32_t v = (int32_t)max31855_spiRead32();
    double centigrade;

    if (((uint32_t)v & faultMask) != 0U) {
        return NAN;
    }

    if (((uint32_t)v & 0x80000000UL) != 0U) {
        v = (int32_t)(0xFFFFC000UL | (((uint32_t)v >> 18) & 0x000003FFUL));
    } else {
        v >>= 18;
    }

    centigrade = (double)v;
    centigrade *= 0.25;
    return centigrade;
}

uint8_t max31855_readError(void)
{
    return (uint8_t)(max31855_spiRead32() & 0x07U);
}

double max31855_readFahrenheit(void)
{
    double c = max31855_readCelsius();
    if (isnan(c)) {
        return NAN;
    }
    return c * 9.0 / 5.0 + 32.0;
}

void max31855_setFaultChecks(uint8_t faults)
{
    faultMask = faults & 0x07U;
}

void max31855_readData(Max31855Data_t *data)
{
    uint32_t raw;
    int32_t thermo;
    uint32_t internal_raw;
    int16_t internal_signed;

    if (!initialized) {
        max31855_begin();
    }

    raw = max31855_spiRead32();
    data->raw = raw;
    data->last_update_ms = HAL_GetTick();

    internal_raw = (raw >> 4) & 0x0FFFU;
    if ((internal_raw & 0x0800U) != 0U) {
        internal_signed = (int16_t)(0xF000U | internal_raw);
    } else {
        internal_signed = (int16_t)internal_raw;
    }
    data->internal_c = (float)internal_signed * 0.0625f;

    data->fault = (uint8_t)(raw & 0x07U);
    if ((raw & faultMask) == 0U) {
        if ((raw & 0x80000000UL) != 0U) {
            thermo = (int32_t)(0xFFFFC000UL
                               | ((raw >> 18) & 0x00003FFFUL));
        } else {
            thermo = (int32_t)(raw >> 18);
        }
        data->thermocouple_c = (float)thermo * 0.25f;
#if APP_MAX31855_ABS_TEMP
        if (data->thermocouple_c < 0.0f) {
            data->thermocouple_c = -data->thermocouple_c;
        }
#endif
        data->fault = MAX31855_FAULT_NONE;
        data->valid = true;
    } else {
        data->valid = false;
    }
}
