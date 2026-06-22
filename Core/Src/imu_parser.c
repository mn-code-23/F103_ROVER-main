#include "imu_parser.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static void parse_imu_byte(ImuParser_t *parser, uint8_t c);
static void parse_imu_line(ImuParser_t *parser);
static bool uart_read_byte(ImuParser_t *parser, UART_HandleTypeDef *uart,
                           uint8_t *c);
static int16_t float_to_x10(const char *text);
static void copy_orientation(ImuParser_t *parser, const char *text);

void ImuParser_Init(ImuParser_t *parser)
{
    memset(parser, 0, sizeof(*parser));
    strcpy(parser->data.orientation_geo, "0");
}

void ImuParser_FeedByte(ImuParser_t *parser, uint8_t c)
{
    parser->data.rx_bytes++;
    parse_imu_byte(parser, c);
}

void ImuParser_Poll(ImuParser_t *parser, UART_HandleTypeDef *uart,
                    uint16_t burst)
{
    uint8_t c;

    for (uint16_t i = 0U; i < burst; i++) {
        if (uart_read_byte(parser, uart, &c)) {
            ImuParser_FeedByte(parser, c);
        } else {
            break;
        }
    }
}

static void parse_imu_byte(ImuParser_t *parser, uint8_t c)
{
    if ((c == '\r') || (c == '\n')) {
        if (parser->line_len > 0U) {
            parse_imu_line(parser);
            parser->line_len = 0U;
            parser->line[0] = '\0';
        }
        return;
    }

    if (c < 32U) {
        return;
    }

    if (parser->line_len < (IMU_LINE_MAX - 1U)) {
        parser->line[parser->line_len++] = (char)c;
        parser->line[parser->line_len] = '\0';
        if ((strstr(parser->line, "yaw=") != NULL)
            || (strstr(parser->line, "az_geo_reel=") != NULL)) {
            char *yaw_ptr = strstr(parser->line, "yaw=");
            char *geo_ptr = strstr(parser->line, "az_geo_reel=");
            char *pitch_ptr = strstr(parser->line, "elevation=");
            bool line_complete =
                ((yaw_ptr != NULL) && (strstr(yaw_ptr, "deg") != NULL))
                || ((geo_ptr != NULL) && (pitch_ptr != NULL)
                    && (strstr(pitch_ptr, "deg") != NULL));

            if (line_complete) {
                uint32_t before = parser->data.frame_count;

                parse_imu_line(parser);
                if (parser->data.frame_count != before) {
                    parser->line_len = 0U;
                    parser->line[0] = '\0';
                }
            }
        }
    } else {
        parser->line_len = 0U;
        parser->line[0] = '\0';
        parser->data.parse_errors++;
        return;
    }

}

static void parse_imu_line(ImuParser_t *parser)
{
    char *roll_ptr;
    char *pitch_ptr;
    char *yaw_ptr;
    char *az_mag_ptr;
    char *orientation_ptr;

    roll_ptr = strstr(parser->line, "roll=");
    pitch_ptr = strstr(parser->line, "pitch=");
    yaw_ptr = strstr(parser->line, "yaw=");

    if ((roll_ptr != NULL) && (pitch_ptr != NULL) && (yaw_ptr != NULL)) {
        parser->data.roll_x10 = float_to_x10(roll_ptr + 5);
        parser->data.pitch_x10 = float_to_x10(pitch_ptr + 6);
        parser->data.yaw_x10 = float_to_x10(yaw_ptr + 4);
        parser->data.az_mag_x10 = parser->data.yaw_x10;
        strcpy(parser->data.orientation_geo, "0");
        parser->data.valid = true;
        parser->data.last_update_ms = HAL_GetTick();
        parser->data.frame_count++;
        return;
    }

    roll_ptr = strstr(parser->line, "gite=");
    pitch_ptr = strstr(parser->line, "elevation=");
    yaw_ptr = strstr(parser->line, "az_geo_reel=");
    az_mag_ptr = strstr(parser->line, "az_mag=");
    orientation_ptr = strstr(parser->line, "orientation_geo=");

    if ((roll_ptr == NULL) || (pitch_ptr == NULL) || (yaw_ptr == NULL)
        || (orientation_ptr == NULL)) {
        return;
    }

    parser->data.roll_x10 = float_to_x10(roll_ptr + 5);
    parser->data.pitch_x10 = float_to_x10(pitch_ptr + 10);
    parser->data.yaw_x10 = float_to_x10(yaw_ptr + 12);
    parser->data.az_mag_x10 = (az_mag_ptr != NULL)
                                  ? float_to_x10(az_mag_ptr + 7)
                                  : parser->data.yaw_x10;
    copy_orientation(parser, orientation_ptr + 16);
    parser->data.valid = true;
    parser->data.last_update_ms = HAL_GetTick();
    parser->data.frame_count++;
}

static bool uart_read_byte(ImuParser_t *parser, UART_HandleTypeDef *uart,
                           uint8_t *c)
{
    uint32_t sr = uart->Instance->SR;

    if ((sr & USART_SR_RXNE) == 0U) {
        if ((sr & USART_SR_ORE) != 0U) {
            volatile uint32_t tmp;

            tmp = uart->Instance->SR;
            tmp = uart->Instance->DR;
            (void)tmp;
            parser->data.parse_errors++;
        }
        return false;
    }

    *c = (uint8_t)(uart->Instance->DR & 0x00FFU);
    if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0U) {
        parser->data.parse_errors++;
    }
    return true;
}

static int16_t float_to_x10(const char *text)
{
    float v = (float)atof(text);
    long x10 = lroundf(v * 10.0f);

    if (x10 > 32767L) {
        x10 = 32767L;
    }
    if (x10 < -32768L) {
        x10 = -32768L;
    }
    return (int16_t)x10;
}

static void copy_orientation(ImuParser_t *parser, const char *text)
{
    uint8_t i = 0U;

    while ((i < (sizeof(parser->data.orientation_geo) - 1U))
           && (text[i] != '\0') && (text[i] != ',')) {
        parser->data.orientation_geo[i] = text[i];
        i++;
    }
    parser->data.orientation_geo[i] = '\0';
    if (i == 0U) {
        strcpy(parser->data.orientation_geo, "0");
    }
}
