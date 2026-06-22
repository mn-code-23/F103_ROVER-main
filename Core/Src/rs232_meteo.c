#include "rs232_meteo.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static void parse_byte(Rs232MeteoParser_t *parser, uint8_t c);
static void parse_line(Rs232MeteoParser_t *parser);
static int16_t atof_x10(const char *text);

void Rs232Meteo_Init(Rs232MeteoParser_t *parser)
{
    memset(parser, 0, sizeof(*parser));
}

void Rs232Meteo_Poll(Rs232MeteoParser_t *parser, UART_HandleTypeDef *uart,
                     uint16_t burst)
{
    uint8_t c;

    for (uint16_t i = 0U; i < burst; i++) {
        HAL_StatusTypeDef st = HAL_UART_Receive(uart, &c, 1U, 0U);
        if (st == HAL_OK) {
            parse_byte(parser, c);
        } else if (st == HAL_ERROR) {
            __HAL_UART_CLEAR_OREFLAG(uart);
            __HAL_UART_CLEAR_FEFLAG(uart);
            __HAL_UART_CLEAR_NEFLAG(uart);
            parser->data.parse_errors++;
            break;
        } else {
            break;
        }
    }
}

static void parse_byte(Rs232MeteoParser_t *parser, uint8_t c)
{
    if (c == '\r') {
        return;
    }

    if (c == '\n') {
        parser->line[parser->line_len] = '\0';
        if (parser->line_len > 0U) {
            parse_line(parser);
        }
        parser->line_len = 0U;
        return;
    }

    if (parser->line_len >= (RS232_METEO_LINE_MAX - 1U)) {
        parser->line_len = 0U;
        parser->data.parse_errors++;
        return;
    }

    parser->line[parser->line_len++] = (char)c;
}

static void parse_line(Rs232MeteoParser_t *parser)
{
    char copy[RS232_METEO_LINE_MAX];
    char *fields[8] = {0};
    char *tok;
    char *save = NULL;
    int idx = 0;
    long hum;
    long wind_dir;
    long press;

    strncpy(copy, parser->line, sizeof(copy) - 1U);
    copy[sizeof(copy) - 1U] = '\0';

    tok = strtok_r(copy, ",", &save);
    while ((tok != NULL) && (idx < 8)) {
        fields[idx++] = tok;
        tok = strtok_r(NULL, ",", &save);
    }

    /*
     * Generic accepted frame:
     * METEO,tempC,humidityPct,windKmh,windDirDeg,pressureHpa
     */
    if ((idx < 6) || (strstr(fields[0], "MET") == NULL)) {
        return;
    }

    hum = lround(atof(fields[2]));
    wind_dir = lround(atof(fields[4]));
    press = lround(atof(fields[5]));

    if (hum < 0L) {
        hum = 0L;
    }
    if (hum > 100L) {
        hum = 100L;
    }
    if (wind_dir < 0L) {
        wind_dir = 0L;
    }
    if (wind_dir > 359L) {
        wind_dir = 359L;
    }
    if (press < 0L) {
        press = 0L;
    }
    if (press > 65535L) {
        press = 65535L;
    }

    parser->data.temp_air_x10 = atof_x10(fields[1]);
    parser->data.humidity = (uint8_t)hum;
    parser->data.wind_spd_x10 = (uint16_t)atof_x10(fields[3]);
    parser->data.wind_dir = (uint16_t)wind_dir;
    parser->data.pressure_hpa = (uint16_t)press;
    parser->data.valid = true;
    parser->data.last_update_ms = HAL_GetTick();
}

static int16_t atof_x10(const char *text)
{
    long x10 = lround(atof(text) * 10.0);

    if (x10 > 32767L) {
        x10 = 32767L;
    }
    if (x10 < -32768L) {
        x10 = -32768L;
    }
    return (int16_t)x10;
}
