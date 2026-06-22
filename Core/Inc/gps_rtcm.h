#ifndef GPS_RTCM_H
#define GPS_RTCM_H

#include "main.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define GPS_RTCM_MSG_MAX       1200U
#define GPS_NMEA_LINE_MAX      128U
#define GPS_MGRS_TEXT_MAX      22U
#define GPS_UBX_PAYLOAD_MAX    128U

typedef struct {
    bool valid;
    uint8_t fix;
    uint8_t sats;
    int32_t lat_e7;
    int32_t lon_e7;
    int32_t alt_cm;
    uint16_t hdop_x10;
    uint8_t zone;
    char band;
    uint32_t east_m;
    uint32_t north_m;
    char mgrs[GPS_MGRS_TEXT_MAX];
    uint32_t last_update_ms;
} GpsPosition_t;

typedef struct {
    uint32_t msg_total;
    uint32_t bytes_in;
    uint32_t bytes_rtcm_out;
    uint32_t nmea_gga_total;
    uint32_t ubx_nav_pvt_total;
    uint32_t parse_errors;
    uint32_t last_rtcm_ms;
    uint16_t last_type;
    uint16_t last_len;
    bool rtcm_seen;
} RtcmStats_t;

typedef struct {
    GpsPosition_t position;
    RtcmStats_t rtcm;

    uint8_t rtcm_msg[GPS_RTCM_MSG_MAX];
    uint16_t rtcm_len;
    uint16_t payload_len;
    bool in_rtcm;

    char nmea_line[GPS_NMEA_LINE_MAX];
    uint16_t nmea_len;
    bool capture_nmea;
    bool capture_gga;

    uint8_t ubx_state;
    uint8_t ubx_cls;
    uint8_t ubx_id;
    uint16_t ubx_len;
    uint16_t ubx_pos;
    uint8_t ubx_ck_a;
    uint8_t ubx_ck_b;
    uint8_t ubx_payload[GPS_UBX_PAYLOAD_MAX];
} GpsRtcmParser_t;

void GpsRtcm_Init(GpsRtcmParser_t *parser);
void GpsRtcm_FeedByte(GpsRtcmParser_t *parser, uint8_t c,
                      UART_HandleTypeDef *rtcm_out_uart);
void GpsRtcm_FeedByteDual(GpsRtcmParser_t *parser, uint8_t c,
                          UART_HandleTypeDef *rtcm_out_uart_a,
                          UART_HandleTypeDef *rtcm_out_uart_b);
void GpsRtcm_Poll(GpsRtcmParser_t *parser, UART_HandleTypeDef *rx_uart,
                  UART_HandleTypeDef *rtcm_out_uart, uint16_t burst);
void GpsRtcm_PollDual(GpsRtcmParser_t *parser, UART_HandleTypeDef *rx_uart,
                      UART_HandleTypeDef *rtcm_out_uart_a,
                      UART_HandleTypeDef *rtcm_out_uart_b,
                      uint16_t burst);

const GpsPosition_t *GpsRtcm_Position(const GpsRtcmParser_t *parser);
const RtcmStats_t *GpsRtcm_RtcmStats(const GpsRtcmParser_t *parser);
const char *GpsRtcm_TypeName(uint16_t type);

#endif /* GPS_RTCM_H */
