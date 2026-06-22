#include "app_output.h"
#include "app_config.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

static void tx_line(UART_HandleTypeDef *uart, const char *line);

void AppOutput_SendTelemetry(UART_HandleTypeDef *uart,
                             const AppOutputSnapshot_t *snapshot)
{
    char line[180];
    const GpsPosition_t *gps = snapshot->gps;
    const RtcmStats_t *rtcm = snapshot->rtcm;
    const T9602Data_t *ambient = snapshot->ambient;
    const Max31855Data_t *powder = snapshot->powder;
    const ImuData_t *imu = snapshot->imu;
    const Vector21Data_t *vector = snapshot->vector;
    const Rs232MeteoData_t *rs232 = snapshot->meteo_rs232;
    const WeatherStationData *weather = snapshot->weather_station;
    bool weather_ok = (snapshot->weather_status == WEATHER_STATUS_OK)
                      && (weather != NULL);

    snprintf(line, sizeof(line),
             "#POS,%u,%u,%u,%c,%lu,%lu,%s,%ld\r\n",
             gps && gps->valid ? gps->fix : 0U,
             gps && gps->valid ? gps->sats : 0U,
             gps && gps->valid ? gps->zone : 0U,
             gps && gps->valid ? gps->band : '0',
             gps && gps->valid ? (unsigned long)gps->east_m : 0UL,
             gps && gps->valid ? (unsigned long)gps->north_m : 0UL,
             gps && gps->valid ? gps->mgrs : "0",
             gps && gps->valid ? (long)gps->alt_cm : 0L);
    tx_line(uart, line);

    snprintf(line, sizeof(line),
             "#METEO,%d,%u,%d,%u,%u,%u\r\n",
             weather_ok
                 ? (int)(weather->temperature_c_x100 / 10)
                 : (ambient && ambient->valid
                        ? ambient->temp_air_x10
                        : (rs232 && rs232->valid ? rs232->temp_air_x10 : 0)),
             weather_ok
                 ? (uint8_t)((weather->humidity_pct_x100 + 50U) / 100U)
                 : (ambient && ambient->valid
                        ? ambient->humidity
                        : (rs232 && rs232->valid ? rs232->humidity : 0U)),
             powder && powder->valid
                 ? (int)lroundf(powder->thermocouple_c * 10.0f)
                 : 0,
             weather_ok
                 ? (uint16_t)((weather->wind_speed_m_s_x100 + 5U) / 10U)
                 : (rs232 && rs232->valid ? rs232->wind_spd_x10 : 0U),
             weather_ok
                 ? (uint16_t)((weather->wind_direction_deg_x10 + 5U) / 10U)
                 : (rs232 && rs232->valid ? rs232->wind_dir : 0U),
             weather_ok
                 ? (uint16_t)((weather->pressure_hpa_x10 + 5U) / 10U)
                 : (rs232 && rs232->valid ? rs232->pressure_hpa : 0U));
    tx_line(uart, line);

    snprintf(line, sizeof(line), "#IMU,%u,%d,%d,%d,%d\r\n",
             imu && imu->valid ? 1U : 0U,
             imu && imu->valid ? imu->yaw_x10 : 0,
             imu && imu->valid ? imu->pitch_x10 : 0,
             imu && imu->valid ? imu->roll_x10 : 0,
             imu && imu->valid ? imu->yaw_x10 : 0);
    tx_line(uart, line);

    snprintf(line, sizeof(line), "#V21,%u,%u,%d,%d\r\n",
             vector && vector->valid ? 1U : 0U,
             vector && vector->valid ? vector->range_m : 0U,
             vector && vector->valid ? vector->azm_x10 : 0,
             vector && vector->valid ? vector->elv_x10 : 0);
    tx_line(uart, line);

    snprintf(line, sizeof(line), "#RTCM,%lu,%u,%u,%lu\r\n",
             rtcm ? (unsigned long)rtcm->msg_total : 0UL,
             rtcm ? rtcm->last_type : 0U,
             rtcm ? rtcm->last_len : 0U,
             rtcm ? (unsigned long)rtcm->parse_errors : 0UL);
    tx_line(uart, line);

#if APP_ENABLE_DEBUG_OUTPUT
    snprintf(line, sizeof(line),
             "#DBG,%lu,%lu,%lu,%lu,%lu,%lu,%u,%u\r\n",
             rtcm ? (unsigned long)rtcm->bytes_in : 0UL,
             rtcm ? (unsigned long)rtcm->nmea_gga_total : 0UL,
             rtcm ? (unsigned long)rtcm->ubx_nav_pvt_total : 0UL,
             imu ? (unsigned long)imu->rx_bytes : 0UL,
             imu ? (unsigned long)imu->frame_count : 0UL,
             imu ? (unsigned long)imu->parse_errors : 0UL,
             powder && powder->valid ? 1U : 0U,
             powder ? powder->fault : 0U);
    tx_line(uart, line);
#endif
}

static void tx_line(UART_HandleTypeDef *uart, const char *line)
{
    HAL_UART_Transmit(uart, (uint8_t *)line, (uint16_t)strlen(line), 200U);
}
