#include "gps_rtcm.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static bool dm_to_e7(const char *field, char hemi, int32_t *out);
static bool parse_gga_sentence(GpsRtcmParser_t *parser, const char *line);
static void parse_rtcm_byte(GpsRtcmParser_t *parser, uint8_t c,
                            UART_HandleTypeDef *rtcm_out_uart_a,
                            UART_HandleTypeDef *rtcm_out_uart_b);
static void parse_nmea_byte(GpsRtcmParser_t *parser, uint8_t c);
static void parse_ubx_byte(GpsRtcmParser_t *parser, uint8_t c);
static bool uart_read_byte(GpsRtcmParser_t *parser, UART_HandleTypeDef *uart,
                           uint8_t *c);
static bool rtcm_crc_ok(const uint8_t *msg, uint16_t len);
static uint32_t rtcm_crc24q(const uint8_t *data, uint16_t len);
static void ubx_ck_update(GpsRtcmParser_t *parser, uint8_t c);
static void handle_ubx_message(GpsRtcmParser_t *parser);
static uint16_t ubx_get_u16(const uint8_t *payload, uint16_t off);
static int32_t ubx_get_i32(const uint8_t *payload, uint16_t off);
static void parse_stream_byte(GpsRtcmParser_t *parser, uint8_t c,
                              UART_HandleTypeDef *rtcm_out_uart_a,
                              UART_HandleTypeDef *rtcm_out_uart_b);
static void transmit_rtcm(GpsRtcmParser_t *parser,
                          UART_HandleTypeDef *uart);
static void latlon_to_utm_mgrs(double lat, double lon, uint8_t *zone,
                               char *band, uint32_t *east_m,
                               uint32_t *north_m, char *mgrs,
                               size_t mgrs_size);

void GpsRtcm_Init(GpsRtcmParser_t *parser)
{
    memset(parser, 0, sizeof(*parser));
    parser->position.mgrs[0] = '0';
    parser->position.mgrs[1] = '\0';
}

void GpsRtcm_FeedByte(GpsRtcmParser_t *parser, uint8_t c,
                      UART_HandleTypeDef *rtcm_out_uart)
{
    GpsRtcm_FeedByteDual(parser, c, rtcm_out_uart, NULL);
}

void GpsRtcm_FeedByteDual(GpsRtcmParser_t *parser, uint8_t c,
                          UART_HandleTypeDef *rtcm_out_uart_a,
                          UART_HandleTypeDef *rtcm_out_uart_b)
{
    parser->rtcm.bytes_in++;
    parse_stream_byte(parser, c, rtcm_out_uart_a, rtcm_out_uart_b);
}

void GpsRtcm_Poll(GpsRtcmParser_t *parser, UART_HandleTypeDef *rx_uart,
                  UART_HandleTypeDef *rtcm_out_uart, uint16_t burst)
{
    GpsRtcm_PollDual(parser, rx_uart, rtcm_out_uart, NULL, burst);
}

void GpsRtcm_PollDual(GpsRtcmParser_t *parser, UART_HandleTypeDef *rx_uart,
                      UART_HandleTypeDef *rtcm_out_uart_a,
                      UART_HandleTypeDef *rtcm_out_uart_b,
                      uint16_t burst)
{
    uint8_t c;

    for (uint16_t i = 0U; i < burst; i++) {
        if (uart_read_byte(parser, rx_uart, &c)) {
            GpsRtcm_FeedByteDual(parser, c, rtcm_out_uart_a,
                                 rtcm_out_uart_b);
        } else {
            break;
        }
    }
}

const GpsPosition_t *GpsRtcm_Position(const GpsRtcmParser_t *parser)
{
    return &parser->position;
}

const RtcmStats_t *GpsRtcm_RtcmStats(const GpsRtcmParser_t *parser)
{
    return &parser->rtcm;
}

const char *GpsRtcm_TypeName(uint16_t type)
{
    switch (type) {
    case 1005:
    case 1006:
        return "PosBase";
    case 1074:
    case 1077:
        return "GPS-MSM";
    case 1084:
    case 1087:
        return "GLO-MSM";
    case 1094:
    case 1097:
        return "GAL-MSM";
    case 1124:
    case 1127:
        return "BDS-MSM";
    case 1230:
        return "GLO-Bias";
    default:
        return "Autre";
    }
}

static bool uart_read_byte(GpsRtcmParser_t *parser, UART_HandleTypeDef *uart,
                           uint8_t *c)
{
    if (__HAL_UART_GET_FLAG(uart, UART_FLAG_ORE) != RESET) {
        __HAL_UART_CLEAR_OREFLAG(uart);
        parser->rtcm.parse_errors++;
        return false;
    }
    if (__HAL_UART_GET_FLAG(uart, UART_FLAG_FE) != RESET) {
        __HAL_UART_CLEAR_FEFLAG(uart);
        parser->rtcm.parse_errors++;
        return false;
    }
    if (__HAL_UART_GET_FLAG(uart, UART_FLAG_NE) != RESET) {
        __HAL_UART_CLEAR_NEFLAG(uart);
        parser->rtcm.parse_errors++;
        return false;
    }
    if (__HAL_UART_GET_FLAG(uart, UART_FLAG_RXNE) == RESET) {
        return false;
    }

    *c = (uint8_t)(uart->Instance->DR & 0x00FFU);
    return true;
}

static void parse_stream_byte(GpsRtcmParser_t *parser, uint8_t c,
                              UART_HandleTypeDef *rtcm_out_uart_a,
                              UART_HandleTypeDef *rtcm_out_uart_b)
{
    if (parser->in_rtcm) {
        parse_rtcm_byte(parser, c, rtcm_out_uart_a, rtcm_out_uart_b);
    } else if (parser->ubx_state != 0U) {
        parse_ubx_byte(parser, c);
    } else if (parser->capture_nmea) {
        parse_nmea_byte(parser, c);
    } else if (c == 0xD3U) {
        parse_rtcm_byte(parser, c, rtcm_out_uart_a, rtcm_out_uart_b);
    } else if (c == 0xB5U) {
        parse_ubx_byte(parser, c);
    } else if (c == '$') {
        parse_nmea_byte(parser, c);
    }
}

static void parse_rtcm_byte(GpsRtcmParser_t *parser, uint8_t c,
                            UART_HandleTypeDef *rtcm_out_uart_a,
                            UART_HandleTypeDef *rtcm_out_uart_b)
{
    uint16_t total_len;

    if (!parser->in_rtcm) {
        if (c == 0xD3U) {
            parser->rtcm_len = 0U;
            parser->payload_len = 0U;
            parser->in_rtcm = true;
            parser->rtcm_msg[parser->rtcm_len++] = c;
        }
        return;
    }

    if (parser->rtcm_len >= GPS_RTCM_MSG_MAX) {
        parser->rtcm.parse_errors++;
        parser->rtcm_len = 0U;
        parser->payload_len = 0U;
        parser->in_rtcm = false;
        return;
    }

    parser->rtcm_msg[parser->rtcm_len++] = c;

    if (parser->rtcm_len == 3U) {
        parser->payload_len =
            (uint16_t)(((uint16_t)(parser->rtcm_msg[1] & 0x03U) << 8)
                       | parser->rtcm_msg[2]);
        if (parser->payload_len > 1023U) {
            parser->rtcm.parse_errors++;
            parser->rtcm_len = 0U;
            parser->payload_len = 0U;
            parser->in_rtcm = false;
            return;
        }
    }

    total_len = (uint16_t)(3U + parser->payload_len + 3U);
    if ((parser->rtcm_len >= 5U) && (parser->rtcm_len == total_len)) {
        uint16_t type;

        if ((parser->payload_len < 2U)
            || !rtcm_crc_ok(parser->rtcm_msg, parser->rtcm_len)) {
            parser->rtcm.parse_errors++;
            parser->rtcm_len = 0U;
            parser->payload_len = 0U;
            parser->in_rtcm = false;
            return;
        }

        type = (uint16_t)(((uint16_t)parser->rtcm_msg[3] << 4)
                          | (parser->rtcm_msg[4] >> 4));

        parser->rtcm.msg_total++;
        parser->rtcm.rtcm_seen = true;
        parser->rtcm.last_rtcm_ms = HAL_GetTick();
        parser->rtcm.last_type = type;
        parser->rtcm.last_len = parser->rtcm_len;

        transmit_rtcm(parser, rtcm_out_uart_a);
        if (rtcm_out_uart_b != rtcm_out_uart_a) {
            transmit_rtcm(parser, rtcm_out_uart_b);
        }

        parser->rtcm_len = 0U;
        parser->payload_len = 0U;
        parser->in_rtcm = false;
    }
}

static void transmit_rtcm(GpsRtcmParser_t *parser, UART_HandleTypeDef *uart)
{
    if (uart == NULL) {
        return;
    }

    if (HAL_UART_Transmit(uart, parser->rtcm_msg, parser->rtcm_len,
                          500U) == HAL_OK) {
        parser->rtcm.bytes_rtcm_out += parser->rtcm_len;
    } else {
        parser->rtcm.parse_errors++;
    }
}

static void parse_nmea_byte(GpsRtcmParser_t *parser, uint8_t c)
{
    if (c == '$') {
        parser->nmea_len = 0U;
        parser->nmea_line[0] = '\0';
        parser->capture_nmea = true;
        parser->capture_gga = false;
    }

    if (!parser->capture_nmea) {
        return;
    }

    if ((c == '\r') || (c == '\n')) {
        if (parser->capture_gga && (parser->nmea_len > 0U)) {
            if (!parse_gga_sentence(parser, parser->nmea_line)) {
                parser->rtcm.parse_errors++;
            }
        }

        parser->nmea_len = 0U;
        parser->capture_nmea = false;
        parser->capture_gga = false;
        return;
    }

    if (parser->nmea_len < (GPS_NMEA_LINE_MAX - 1U)) {
        parser->nmea_line[parser->nmea_len++] = (char)c;
        parser->nmea_line[parser->nmea_len] = '\0';
    } else {
        parser->rtcm.parse_errors++;
        parser->nmea_len = 0U;
        parser->capture_nmea = false;
        parser->capture_gga = false;
        return;
    }

    if (parser->nmea_len == 7U) {
        if ((strncmp(parser->nmea_line, "$GNGGA,", 7) == 0)
            || (strncmp(parser->nmea_line, "$GPGGA,", 7) == 0)) {
            parser->capture_gga = true;
        } else {
            parser->nmea_len = 0U;
            parser->capture_nmea = false;
            parser->capture_gga = false;
            return;
        }
    }

}

static bool rtcm_crc_ok(const uint8_t *msg, uint16_t len)
{
    uint32_t calc;
    uint32_t got;

    if (len < 6U) {
        return false;
    }

    calc = rtcm_crc24q(msg, (uint16_t)(len - 3U));
    got = ((uint32_t)msg[len - 3U] << 16)
          | ((uint32_t)msg[len - 2U] << 8)
          | (uint32_t)msg[len - 1U];
    return calc == got;
}

static uint32_t rtcm_crc24q(const uint8_t *data, uint16_t len)
{
    uint32_t crc = 0U;

    for (uint16_t i = 0U; i < len; i++) {
        crc ^= (uint32_t)data[i] << 16;
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            crc <<= 1;
            if ((crc & 0x01000000UL) != 0U) {
                crc ^= 0x01864CFBUL;
            }
        }
        crc &= 0x00FFFFFFUL;
    }

    return crc;
}

static void parse_ubx_byte(GpsRtcmParser_t *parser, uint8_t c)
{
    switch (parser->ubx_state) {
    case 0U:
        if (c == 0xB5U) {
            parser->ubx_state = 1U;
        }
        break;

    case 1U:
        if (c == 0x62U) {
            parser->ubx_state = 2U;
            parser->ubx_ck_a = 0U;
            parser->ubx_ck_b = 0U;
            parser->ubx_len = 0U;
            parser->ubx_pos = 0U;
        } else if (c != 0xB5U) {
            parser->ubx_state = 0U;
        }
        break;

    case 2U:
        parser->ubx_cls = c;
        ubx_ck_update(parser, c);
        parser->ubx_state = 3U;
        break;

    case 3U:
        parser->ubx_id = c;
        ubx_ck_update(parser, c);
        parser->ubx_state = 4U;
        break;

    case 4U:
        parser->ubx_len = c;
        ubx_ck_update(parser, c);
        parser->ubx_state = 5U;
        break;

    case 5U:
        parser->ubx_len |= (uint16_t)((uint16_t)c << 8);
        ubx_ck_update(parser, c);
        if (parser->ubx_len > GPS_UBX_PAYLOAD_MAX) {
            parser->rtcm.parse_errors++;
            parser->ubx_state = 0U;
        } else {
            parser->ubx_pos = 0U;
            parser->ubx_state = (parser->ubx_len == 0U) ? 7U : 6U;
        }
        break;

    case 6U:
        parser->ubx_payload[parser->ubx_pos++] = c;
        ubx_ck_update(parser, c);
        if (parser->ubx_pos >= parser->ubx_len) {
            parser->ubx_state = 7U;
        }
        break;

    case 7U:
        if (c == parser->ubx_ck_a) {
            parser->ubx_state = 8U;
        } else {
            parser->rtcm.parse_errors++;
            parser->ubx_state = 0U;
        }
        break;

    case 8U:
        if (c == parser->ubx_ck_b) {
            handle_ubx_message(parser);
        } else {
            parser->rtcm.parse_errors++;
        }
        parser->ubx_state = 0U;
        break;

    default:
        parser->ubx_state = 0U;
        break;
    }
}

static void ubx_ck_update(GpsRtcmParser_t *parser, uint8_t c)
{
    parser->ubx_ck_a = (uint8_t)(parser->ubx_ck_a + c);
    parser->ubx_ck_b = (uint8_t)(parser->ubx_ck_b + parser->ubx_ck_a);
}

static void handle_ubx_message(GpsRtcmParser_t *parser)
{
    const uint8_t *p = parser->ubx_payload;
    GpsPosition_t pos;
    uint8_t fix_type;
    uint8_t flags;
    uint8_t carr_soln;
    double lat;
    double lon;

    if ((parser->ubx_cls != 0x01U) || (parser->ubx_id != 0x07U)
        || (parser->ubx_len < 92U)) {
        return;
    }

    memset(&pos, 0, sizeof(pos));
    fix_type = p[20];
    flags = p[21];
    carr_soln = (uint8_t)((flags >> 6) & 0x03U);

    pos.fix = fix_type;
    if (carr_soln == 2U) {
        pos.fix = 4U;
    } else if (carr_soln == 1U) {
        pos.fix = 5U;
    }

    pos.sats = p[23];
    pos.lon_e7 = ubx_get_i32(p, 24U);
    pos.lat_e7 = ubx_get_i32(p, 28U);
    pos.alt_cm = ubx_get_i32(p, 36U) / 10;
    pos.hdop_x10 = (uint16_t)((ubx_get_u16(p, 76U) + 5U) / 10U);
    pos.last_update_ms = HAL_GetTick();
    pos.valid = ((flags & 0x01U) != 0U) && (fix_type >= 2U);

    if (pos.valid) {
        lat = ((double)pos.lat_e7) / 10000000.0;
        lon = ((double)pos.lon_e7) / 10000000.0;
        latlon_to_utm_mgrs(lat, lon, &pos.zone, &pos.band, &pos.east_m,
                           &pos.north_m, pos.mgrs, sizeof(pos.mgrs));
    } else {
        pos.mgrs[0] = '0';
        pos.mgrs[1] = '\0';
    }

    parser->position = pos;
    parser->rtcm.ubx_nav_pvt_total++;
}

static uint16_t ubx_get_u16(const uint8_t *payload, uint16_t off)
{
    return (uint16_t)((uint16_t)payload[off]
                      | ((uint16_t)payload[off + 1U] << 8));
}

static int32_t ubx_get_i32(const uint8_t *payload, uint16_t off)
{
    uint32_t v = ((uint32_t)payload[off])
                 | ((uint32_t)payload[off + 1U] << 8)
                 | ((uint32_t)payload[off + 2U] << 16)
                 | ((uint32_t)payload[off + 3U] << 24);
    return (int32_t)v;
}

static bool parse_gga_sentence(GpsRtcmParser_t *parser, const char *line)
{
    char copy[GPS_NMEA_LINE_MAX];
    char *fields[16] = {0};
    char *tok;
    char *save = NULL;
    int idx = 0;
    int32_t lat_e7;
    int32_t lon_e7;
    double lat;
    double lon;
    double alt;
    double hdop;
    GpsPosition_t pos;

    strncpy(copy, line, sizeof(copy) - 1U);
    copy[sizeof(copy) - 1U] = '\0';

    tok = strtok_r(copy, ",", &save);
    while ((tok != NULL) && (idx < 16)) {
        fields[idx++] = tok;
        tok = strtok_r(NULL, ",", &save);
    }

    if (idx < 10) {
        return false;
    }
    if ((uint8_t)atoi(fields[6] ? fields[6] : "0") == 0U) {
        return false;
    }
    if (!dm_to_e7(fields[2], fields[3] ? fields[3][0] : 'N', &lat_e7)) {
        return false;
    }
    if (!dm_to_e7(fields[4], fields[5] ? fields[5][0] : 'E', &lon_e7)) {
        return false;
    }

    memset(&pos, 0, sizeof(pos));
    lat = ((double)lat_e7) / 10000000.0;
    lon = ((double)lon_e7) / 10000000.0;
    alt = atof(fields[9] ? fields[9] : "0");
    hdop = atof(fields[8] ? fields[8] : "0");

    pos.valid = true;
    pos.fix = (uint8_t)atoi(fields[6] ? fields[6] : "0");
    pos.sats = (uint8_t)atoi(fields[7] ? fields[7] : "0");
    pos.lat_e7 = lat_e7;
    pos.lon_e7 = lon_e7;
    pos.alt_cm = (int32_t)llround(alt * 100.0);
    pos.hdop_x10 = (uint16_t)llround(hdop * 10.0);
    pos.last_update_ms = HAL_GetTick();
    latlon_to_utm_mgrs(lat, lon, &pos.zone, &pos.band, &pos.east_m,
                       &pos.north_m, pos.mgrs, sizeof(pos.mgrs));

    parser->position = pos;
    parser->rtcm.nmea_gga_total++;
    return true;
}

static bool dm_to_e7(const char *field, char hemi, int32_t *out)
{
    double raw;
    double degrees;
    double minutes;
    double decimal;

    if ((field == NULL) || (*field == '\0')) {
        return false;
    }

    raw = atof(field);
    degrees = floor(raw / 100.0);
    minutes = raw - (degrees * 100.0);
    decimal = degrees + (minutes / 60.0);

    if ((hemi == 'S') || (hemi == 'W')) {
        decimal = -decimal;
    }

    *out = (int32_t)llround(decimal * 10000000.0);
    return true;
}

static char lat_band(double lat)
{
    static const char bands[] = "CDEFGHJKLMNPQRSTUVWX";
    int idx;

    if (lat <= -80.0) {
        return 'C';
    }
    if (lat >= 84.0) {
        return 'X';
    }

    idx = (int)floor((lat + 80.0) / 8.0);
    if (idx < 0) {
        idx = 0;
    }
    if (idx > 19) {
        idx = 19;
    }
    return bands[idx];
}

static char mgrs_col(uint8_t zone, uint32_t east100k)
{
    static const char *sets[3] = {"ABCDEFGH", "JKLMNPQR", "STUVWXYZ"};
    uint8_t set = (uint8_t)((zone - 1U) % 3U);
    uint32_t idx = (east100k == 0U) ? 0U : (east100k - 1U);

    if (idx > 7U) {
        idx = 7U;
    }
    return sets[set][idx];
}

static char mgrs_row(uint8_t zone, uint32_t north100k)
{
    static const char rows[] = "ABCDEFGHJKLMNPQRSTUV";
    uint8_t set = (uint8_t)((zone - 1U) % 6U);
    uint32_t off = ((set % 2U) == 0U) ? 0U : 5U;

    return rows[(north100k + off) % 20U];
}

static void latlon_to_utm_mgrs(double lat, double lon, uint8_t *zone,
                               char *band, uint32_t *east_m,
                               uint32_t *north_m, char *mgrs,
                               size_t mgrs_size)
{
    const double a = 6378137.0;
    const double ecc_squared = 0.00669437999014;
    const double k0 = 0.9996;
    double lat_rad;
    double lon_rad;
    double lon_origin;
    double lon_origin_rad;
    double ecc_prime_squared;
    double n;
    double t;
    double c;
    double aa;
    double m;
    double easting;
    double northing;
    uint32_t east100k;
    uint32_t north100k;
    uint32_t east_rem;
    uint32_t north_rem;

    *zone = (uint8_t)floor((lon + 180.0) / 6.0) + 1U;
    if (*zone < 1U) {
        *zone = 1U;
    }
    if (*zone > 60U) {
        *zone = 60U;
    }

    *band = lat_band(lat);
    lat_rad = lat * (M_PI / 180.0);
    lon_rad = lon * (M_PI / 180.0);
    lon_origin = ((double)(*zone) - 1.0) * 6.0 - 180.0 + 3.0;
    lon_origin_rad = lon_origin * (M_PI / 180.0);
    ecc_prime_squared = ecc_squared / (1.0 - ecc_squared);
    n = a / sqrt(1.0 - ecc_squared * sin(lat_rad) * sin(lat_rad));
    t = tan(lat_rad) * tan(lat_rad);
    c = ecc_prime_squared * cos(lat_rad) * cos(lat_rad);
    aa = cos(lat_rad) * (lon_rad - lon_origin_rad);
    m = a * ((1.0 - ecc_squared / 4.0
              - 3.0 * ecc_squared * ecc_squared / 64.0
              - 5.0 * ecc_squared * ecc_squared * ecc_squared / 256.0) * lat_rad
             - (3.0 * ecc_squared / 8.0
                + 3.0 * ecc_squared * ecc_squared / 32.0
                + 45.0 * ecc_squared * ecc_squared * ecc_squared / 1024.0)
                   * sin(2.0 * lat_rad)
             + (15.0 * ecc_squared * ecc_squared / 256.0
                + 45.0 * ecc_squared * ecc_squared * ecc_squared / 1024.0)
                   * sin(4.0 * lat_rad)
             - (35.0 * ecc_squared * ecc_squared * ecc_squared / 3072.0)
                   * sin(6.0 * lat_rad));

    easting = k0 * n
                  * (aa + (1.0 - t + c) * aa * aa * aa / 6.0
                     + (5.0 - 18.0 * t + t * t + 72.0 * c
                        - 58.0 * ecc_prime_squared)
                           * aa * aa * aa * aa * aa / 120.0)
              + 500000.0;

    northing = k0
               * (m + n * tan(lat_rad)
                          * (aa * aa / 2.0
                             + (5.0 - t + 9.0 * c + 4.0 * c * c)
                                   * aa * aa * aa * aa / 24.0
                             + (61.0 - 58.0 * t + t * t + 600.0 * c
                                - 330.0 * ecc_prime_squared)
                                   * aa * aa * aa * aa * aa * aa / 720.0));
    if (lat < 0.0) {
        northing += 10000000.0;
    }

    *east_m = (uint32_t)llround(easting);
    *north_m = (uint32_t)llround(northing);
    east100k = *east_m / 100000U;
    north100k = *north_m / 100000U;
    east_rem = *east_m % 100000U;
    north_rem = *north_m % 100000U;

    snprintf(mgrs, mgrs_size, "%02u%c%c%c%05lu%05lu",
             (unsigned int)*zone, *band, mgrs_col(*zone, east100k),
             mgrs_row(*zone, north100k), (unsigned long)east_rem,
             (unsigned long)north_rem);
}
