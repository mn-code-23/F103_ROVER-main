#ifndef VECTOR21_H
#define VECTOR21_H

#include "main.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define VECTOR21_FRAME_MAX     16U
#define VECTOR21_BURST_MS      500U

typedef struct {
    bool valid;
    uint16_t range_m;
    float range_precise_m;
    int16_t azm_x10;
    int16_t elv_x10;
    bool range_is_horizontal;
    bool calc_valid;
    float calc_dist_3d_m;
    float calc_dist_horiz_m;
    float calc_denivelee_m;
    float calc_gisement_deg;
    float calc_site_deg;
    uint32_t calc_count;
    uint32_t calc_last_update_ms;
    uint32_t last_update_ms;
    uint32_t frame_count;
    uint32_t checksum_errors;
    uint32_t parse_errors;
} Vector21Data_t;

typedef struct {
    float range_m;
    float azm_deg;
    float elv_deg;
    bool has_range;
    bool has_azm;
    bool has_elv;
    bool range_is_horizontal;
} Vector21Current_t;

typedef struct {
    bool valid;
    float range_m;
    float azm_deg;
    float elv_deg;
    bool range_is_horizontal;
    double x;
    double y;
    double z;
} Vector21Point_t;

typedef struct {
    Vector21Data_t data;
    Vector21Current_t current;
    Vector21Point_t p1;
    char rx_frame[VECTOR21_FRAME_MAX];
    size_t rx_len;
    uint32_t last_frame_tick;
} Vector21Parser_t;

void Vector21_Init(Vector21Parser_t *parser);
void Vector21_Poll(Vector21Parser_t *parser, UART_HandleTypeDef *uart,
                   uint16_t burst);

#endif /* VECTOR21_H */
