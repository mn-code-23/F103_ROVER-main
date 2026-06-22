#ifndef RS232_METEO_H
#define RS232_METEO_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define RS232_METEO_LINE_MAX 96U

typedef struct {
    bool valid;
    int16_t temp_air_x10;
    uint8_t humidity;
    uint16_t wind_spd_x10;
    uint16_t wind_dir;
    uint16_t pressure_hpa;
    uint32_t last_update_ms;
    uint32_t parse_errors;
} Rs232MeteoData_t;

typedef struct {
    Rs232MeteoData_t data;
    char line[RS232_METEO_LINE_MAX];
    uint16_t line_len;
} Rs232MeteoParser_t;

void Rs232Meteo_Init(Rs232MeteoParser_t *parser);
void Rs232Meteo_Poll(Rs232MeteoParser_t *parser, UART_HandleTypeDef *uart,
                     uint16_t burst);

#endif /* RS232_METEO_H */
