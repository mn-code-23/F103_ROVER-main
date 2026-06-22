/**
  ******************************************************************************
  * @file    lcd_menu.h
  * @brief   Menu LCD ST7920 128x64 via U8G2 / SPI2.
  *
  *          Wiring:
  *          PB13 = SCK, PB15 = MOSI/SID, PB12 = CS, PB14 = RST
  ******************************************************************************
  */
#ifndef LCD_MENU_H
#define LCD_MENU_H

#include "main.h"
#include "u8g2.h"
#include <stdbool.h>
#include <stdint.h>

#define LCD_CS_PORT   GPIOB
#define LCD_CS_PIN    GPIO_PIN_12
#define LCD_RST_PORT  GPIOB
#define LCD_RST_PIN   GPIO_PIN_14

#define LCD_NUM_PAGES  6

typedef enum {
    PAGE_GPS = 0,
    PAGE_METEO,
    PAGE_INS,
    PAGE_V21,
    PAGE_TIR,
    PAGE_SYS
} MenuPage_t;

typedef struct {
    bool     valid;
    uint8_t  fix;
    uint8_t  sats;
    char     mgrs[22];
    int32_t  lat_e7;
    int32_t  lon_e7;
    int32_t  alt_cm;
    uint16_t hdop_x10;
    uint8_t  zone;
    char     band;
    uint32_t east_m;
    uint32_t north_m;
} GpsData_t;

typedef struct {
    int16_t  temp_air_x10;
    int16_t  temp_pdr_x10;
    uint16_t wind_spd_x10;
    uint16_t wind_dir;
    uint16_t pressure_hpa;
    uint8_t  humidity;
} MeteoData_t;

typedef struct {
    int16_t  azm_x10;
    int16_t  elv_x10;
    int16_t  git_x10;
    uint16_t cap_x10;
    bool     valid;
} InsData_t;

typedef struct {
    uint16_t range_m;
    int16_t  azm_x10;
    int16_t  elv_x10;
    char     mgrs_tgt[22];
    bool     valid;
} VectorData_t;

typedef struct {
    uint16_t nb_tirs;
    uint8_t  charge;
    int16_t  hausse_mil;
    int16_t  derive_mil;
    char     mgrs_tgt[22];
} TirData_t;

typedef struct {
    bool     rtcm_ok;
    uint16_t rtcm_kbps_x10;
    bool     radio_ok;
    uint16_t bat_mv;
    uint32_t uptime_s;
} SysData_t;

#define ICON_W 10
#define ICON_H 10

static const uint8_t icon_gps[] = {
    0x84, 0x00, 0xCC, 0x00, 0x78, 0x00, 0x33, 0x03,
    0xF9, 0x02, 0x79, 0x02, 0x33, 0x03, 0x78, 0x00,
    0xCC, 0x00, 0x84, 0x00
};

static const uint8_t icon_meteo[] = {
    0x00, 0x00, 0x38, 0x00, 0x44, 0x00, 0x42, 0x01,
    0x81, 0x02, 0x01, 0x02, 0x01, 0x02, 0xFF, 0x03,
    0xFE, 0x01, 0x00, 0x00
};

static const uint8_t icon_ins[] = {
    0x78, 0x00, 0x86, 0x01, 0x01, 0x02, 0x71, 0x02,
    0x89, 0x02, 0x89, 0x02, 0x71, 0x02, 0x01, 0x02,
    0x86, 0x01, 0x78, 0x00
};

static const uint8_t icon_v21[] = {
    0x00, 0x00, 0xCE, 0x01, 0xDF, 0x03, 0xBF, 0x03,
    0x7F, 0x03, 0x7F, 0x03, 0xBF, 0x03, 0xDF, 0x03,
    0xCE, 0x01, 0x00, 0x00
};

static const uint8_t icon_tir[] = {
    0x30, 0x00, 0x30, 0x00, 0x30, 0x00, 0x00, 0x00,
    0xC7, 0x03, 0xC7, 0x03, 0x00, 0x00, 0x30, 0x00,
    0x30, 0x00, 0x30, 0x00
};

static const uint8_t icon_sys[] = {
    0x30, 0x00, 0x78, 0x00, 0xFE, 0x01, 0xCF, 0x03,
    0xC7, 0x03, 0xC7, 0x03, 0xCF, 0x03, 0xFE, 0x01,
    0x78, 0x00, 0x30, 0x00
};

uint8_t u8g2_stm32_spi_byte_cb(u8x8_t *u8x8, uint8_t msg,
                                uint8_t arg_int, void *arg_ptr);

uint8_t u8g2_stm32_gpio_and_delay_cb(u8x8_t *u8x8, uint8_t msg,
                                      uint8_t arg_int, void *arg_ptr);

void LCD_Init(u8g2_t *u8g2);

void LCD_DrawPage(u8g2_t *u8g2, MenuPage_t page,
                  const GpsData_t *gps,
                  const MeteoData_t *meteo,
                  const InsData_t *ins,
                  const VectorData_t *v21,
                  const TirData_t *tir,
                  const SysData_t *sys);

#endif /* LCD_MENU_H */
