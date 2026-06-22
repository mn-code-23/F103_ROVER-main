#include "vector21.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static void parse_byte(Vector21Parser_t *parser, uint8_t byte);
static void parse_frame(Vector21Parser_t *parser, const char *frame,
                        size_t len);
static void finish_burst(Vector21Parser_t *parser);
static void point_from_current(const Vector21Current_t *current,
                               Vector21Point_t *point);
static void point_to_cart(Vector21Point_t *point);
static void update_pair_calc(Vector21Parser_t *parser,
                             const Vector21Point_t *point);
static uint8_t validate_checksum(const char *frame, size_t len);
static void compute_checksum(const char *frame, size_t len, char *cs_out);
static int16_t float_to_x10(float value);

void Vector21_Init(Vector21Parser_t *parser)
{
    memset(parser, 0, sizeof(*parser));
}

void Vector21_Poll(Vector21Parser_t *parser, UART_HandleTypeDef *uart,
                   uint16_t burst)
{
    uint8_t c;
    uint32_t now;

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

    now = HAL_GetTick();
    if ((parser->last_frame_tick != 0U)
        && ((now - parser->last_frame_tick) > VECTOR21_BURST_MS)) {
        finish_burst(parser);
        parser->last_frame_tick = 0U;
    }
}

static void parse_byte(Vector21Parser_t *parser, uint8_t byte)
{
    if (byte == '\n') {
        return;
    }

    if (byte == '\r') {
        parser->rx_frame[parser->rx_len] = '\0';
        if (parser->rx_len > 0U) {
            parse_frame(parser, parser->rx_frame, parser->rx_len);
        }
        parser->rx_len = 0U;
        return;
    }

    if (parser->rx_len >= (VECTOR21_FRAME_MAX - 1U)) {
        parser->rx_len = 0U;
        parser->data.parse_errors++;
        return;
    }

    parser->rx_frame[parser->rx_len++] = (char)byte;
}

static void parse_frame(Vector21Parser_t *parser, const char *frame,
                        size_t len)
{
    char start;
    size_t nd;
    char value_text[14];
    int32_t raw;

    if (len < 9U) {
        return;
    }

    start = frame[0];
    if ((start != 'd') && (start != 'v') && (start != 'a') && (start != 'e')) {
        if ((start == 'C') || (start == 'R') || (start == 'M')) {
            parser->data.parse_errors++;
        }
        return;
    }

    if (!validate_checksum(frame, len)) {
        parser->data.checksum_errors++;
        return;
    }

    nd = len - 3U;
    if (nd >= sizeof(value_text)) {
        nd = sizeof(value_text) - 1U;
    }
    memcpy(value_text, frame + 1, nd);
    value_text[nd] = '\0';
    raw = (int32_t)atol(value_text);

    if ((parser->last_frame_tick != 0U)
        && ((HAL_GetTick() - parser->last_frame_tick) > VECTOR21_BURST_MS)) {
        finish_burst(parser);
    }
    parser->last_frame_tick = HAL_GetTick();

    switch (start) {
    case 'd':
        parser->current.range_m = (float)raw / 100.0f;
        parser->current.range_is_horizontal = false;
        parser->current.has_range = true;
        break;
    case 'v':
        parser->current.range_m = (float)raw / 100.0f;
        parser->current.range_is_horizontal = true;
        parser->current.has_range = true;
        break;
    case 'a':
        parser->current.azm_deg = (float)raw * 360.0f / 62832.0f;
        parser->current.has_azm = true;
        break;
    case 'e':
        if (raw > 31416L) {
            raw -= 62832L;
        }
        parser->current.elv_deg = (float)raw * 360.0f / 62832.0f;
        parser->current.has_elv = true;
        break;
    default:
        break;
    }

    parser->data.frame_count++;
}

static void finish_burst(Vector21Parser_t *parser)
{
    if (parser->current.has_range && parser->current.has_azm
        && parser->current.has_elv) {
        long range_m = lroundf(parser->current.range_m);
        Vector21Point_t point;

        if (range_m < 0L) {
            range_m = 0L;
        }
        if (range_m > 65535L) {
            range_m = 65535L;
        }

        parser->data.range_m = (uint16_t)range_m;
        parser->data.range_precise_m = parser->current.range_m;
        parser->data.azm_x10 = float_to_x10(parser->current.azm_deg);
        parser->data.elv_x10 = float_to_x10(parser->current.elv_deg);
        parser->data.range_is_horizontal = parser->current.range_is_horizontal;
        parser->data.valid = true;
        parser->data.last_update_ms = HAL_GetTick();

        point_from_current(&parser->current, &point);
        update_pair_calc(parser, &point);
    } else if (parser->current.has_range || parser->current.has_azm
               || parser->current.has_elv) {
        parser->data.parse_errors++;
    }

    memset(&parser->current, 0, sizeof(parser->current));
}

static void point_from_current(const Vector21Current_t *current,
                               Vector21Point_t *point)
{
    memset(point, 0, sizeof(*point));
    point->valid = true;
    point->range_m = current->range_m;
    point->azm_deg = current->azm_deg;
    point->elv_deg = current->elv_deg;
    point->range_is_horizontal = current->range_is_horizontal;
    point_to_cart(point);
}

static void point_to_cart(Vector21Point_t *point)
{
    double az = ((double)point->azm_deg) * (M_PI / 180.0);
    double el = ((double)point->elv_deg) * (M_PI / 180.0);
    double horiz = (double)point->range_m;
    double height;

    if (point->range_is_horizontal) {
        height = horiz * tan(el);
    } else {
        double slope = (double)point->range_m;
        horiz = slope * cos(el);
        height = slope * sin(el);
    }

    point->x = horiz * sin(az);
    point->y = horiz * cos(az);
    point->z = height;
}

static void update_pair_calc(Vector21Parser_t *parser,
                             const Vector21Point_t *point)
{
    double dx;
    double dy;
    double dz;
    double dist_h;
    double dist_3d;
    double gisement;

    if (!parser->p1.valid) {
        parser->p1 = *point;
        parser->data.calc_valid = false;
        parser->data.calc_dist_3d_m = 0.0f;
        parser->data.calc_dist_horiz_m = 0.0f;
        parser->data.calc_denivelee_m = 0.0f;
        parser->data.calc_gisement_deg = 0.0f;
        parser->data.calc_site_deg = 0.0f;
        return;
    }

    dx = point->x - parser->p1.x;
    dy = point->y - parser->p1.y;
    dz = point->z - parser->p1.z;
    dist_h = sqrt((dx * dx) + (dy * dy));
    dist_3d = sqrt((dx * dx) + (dy * dy) + (dz * dz));

    gisement = atan2(dx, dy);
    if (gisement < 0.0) {
        gisement += 2.0 * M_PI;
    }

    parser->data.calc_valid = true;
    parser->data.calc_dist_3d_m = (float)dist_3d;
    parser->data.calc_dist_horiz_m = (float)dist_h;
    parser->data.calc_denivelee_m = (float)dz;
    parser->data.calc_gisement_deg = (float)(gisement * (180.0 / M_PI));
    if (dist_h > 0.001) {
        parser->data.calc_site_deg =
            (float)(atan2(dz, dist_h) * (180.0 / M_PI));
    } else {
        parser->data.calc_site_deg = (dz >= 0.0) ? 90.0f : -90.0f;
    }
    parser->data.calc_count++;
    parser->data.calc_last_update_ms = HAL_GetTick();

    memset(&parser->p1, 0, sizeof(parser->p1));
}

static void compute_checksum(const char *frame, size_t len, char *cs_out)
{
    uint32_t sum = 0U;
    size_t digits;

    if (len < 3U) {
        cs_out[0] = '0';
        cs_out[1] = '0';
        cs_out[2] = '\0';
        return;
    }

    sum += (uint8_t)frame[0];
    digits = len - 3U;
    for (size_t i = 1U; i <= digits; i++) {
        sum += (uint8_t)frame[i];
    }

    snprintf(cs_out, 3U, "%02X", (unsigned int)(sum & 0xFFU));
}

static uint8_t validate_checksum(const char *frame, size_t len)
{
    char cs[3];

    compute_checksum(frame, len, cs);
    return ((frame[len - 2U] == cs[0]) && (frame[len - 1U] == cs[1]))
               ? 1U
               : 0U;
}

static int16_t float_to_x10(float value)
{
    long x10 = lroundf(value * 10.0f);

    if (x10 > 32767L) {
        x10 = 32767L;
    }
    if (x10 < -32768L) {
        x10 = -32768L;
    }
    return (int16_t)x10;
}
