#ifndef APP_OUTPUT_H
#define APP_OUTPUT_H

#include "Max31855.h"
#include "gps_rtcm.h"
#include "imu_parser.h"
#include "rs232_meteo.h"
#include "t9602.h"
#include "vector21.h"
#include "weather_station_modbus.h"

typedef struct {
    const GpsPosition_t *gps;
    const RtcmStats_t *rtcm;
    const T9602Data_t *ambient;
    const Max31855Data_t *powder;
    const ImuData_t *imu;
    const Vector21Data_t *vector;
    const Rs232MeteoData_t *meteo_rs232;
    const WeatherStationData *weather_station;
    WeatherStatus weather_status;
} AppOutputSnapshot_t;

void AppOutput_SendTelemetry(UART_HandleTypeDef *uart,
                             const AppOutputSnapshot_t *snapshot);

#endif /* APP_OUTPUT_H */
