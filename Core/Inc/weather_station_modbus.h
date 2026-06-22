#ifndef WEATHER_STATION_MODBUS_H
#define WEATHER_STATION_MODBUS_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    WEATHER_STATUS_OK = 0,
    WEATHER_STATUS_NOT_INITIALIZED,
    WEATHER_STATUS_BAD_ARGUMENT,
    WEATHER_STATUS_TX_FAILED,
    WEATHER_STATUS_RX_FAILED,
    WEATHER_STATUS_TIMEOUT,
    WEATHER_STATUS_BAD_CRC,
    WEATHER_STATUS_BAD_FRAME,
    WEATHER_STATUS_MODBUS_EXCEPTION
} WeatherStatus;

typedef struct {
    UART_HandleTypeDef *modbus_uart;
    GPIO_TypeDef *de_port;
    uint16_t de_pin;
    GPIO_TypeDef *nre_port;
    uint16_t nre_pin;
    uint8_t slave_id;
    uint32_t rx_timeout_ms;
    uint32_t turnaround_delay_ms;
} WeatherStationConfig;

typedef struct {
    uint16_t raw_temperature;
    uint16_t raw_humidity;
    uint16_t raw_pressure;
    uint16_t raw_wind_speed;
    uint16_t raw_wind_direction;
    uint16_t raw_rainfall;
    uint16_t raw_total_radiation;
    uint16_t raw_illumination;
    uint16_t raw_average_wind_speed;
    uint16_t raw_average_wind_direction;

    int16_t temperature_c_x100;
    uint16_t humidity_pct_x100;
    uint16_t pressure_hpa_x10;
    uint16_t wind_speed_m_s_x100;
    uint16_t wind_direction_deg_x10;
    uint16_t rainfall_mm_x100;
    uint16_t total_radiation_w_m2;
    uint16_t illumination_klux_x100;
    uint16_t average_wind_speed_m_s_x100;
    uint16_t average_wind_direction_deg_x10;

    uint8_t has_average_wind;
} WeatherStationData;

void WeatherStation_Init(const WeatherStationConfig *config);
WeatherStatus WeatherStation_ReadRealtime(WeatherStationData *out);
WeatherStatus WeatherStation_ReadRealtimeExtended(WeatherStationData *out);
WeatherStatus WeatherStation_ReadRealtimeAndAverage(WeatherStationData *out);
const char *WeatherStation_StatusText(WeatherStatus status);
void WeatherStation_DebugPrint(const WeatherStationData *data);

#ifdef __cplusplus
}
#endif

#endif /* WEATHER_STATION_MODBUS_H */
