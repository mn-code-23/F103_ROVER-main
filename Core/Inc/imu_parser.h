#ifndef IMU_PARSER_H
#define IMU_PARSER_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define IMU_LINE_MAX 320U

typedef struct {
    bool valid;
    int32_t ax_mg;
    int32_t ay_mg;
    int32_t az_mg;
    int32_t gx_mdps;
    int32_t gy_mdps;
    int32_t gz_mdps;
    int32_t mx_mg;
    int32_t my_mg;
    int32_t mz_mg;
    int16_t roll_x10;
    int16_t pitch_x10;
    int16_t yaw_x10;
    int16_t az_mag_x10;
    char orientation_geo[4];
    uint32_t rx_bytes;
    uint32_t last_update_ms;
    uint32_t frame_count;
    uint32_t parse_errors;
} ImuData_t;

typedef struct {
    ImuData_t data;
    char line[IMU_LINE_MAX];
    uint16_t line_len;
} ImuParser_t;

void ImuParser_Init(ImuParser_t *parser);
void ImuParser_FeedByte(ImuParser_t *parser, uint8_t c);
void ImuParser_Poll(ImuParser_t *parser, UART_HandleTypeDef *uart,
                    uint16_t burst);

#endif /* IMU_PARSER_H */
