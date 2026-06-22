/**
  ******************************************************************************
  * @file    lcd_menu.c
  * @brief   Menu LCD ST7920 128x64 via U8G2 / SPI2.
  ******************************************************************************
  */
#include "lcd_menu.h"
#include <stdio.h>
#include <string.h>

extern SPI_HandleTypeDef hspi2;

#define FONT_BODY     u8g2_font_5x7_tr
#define FONT_SMALL    u8g2_font_tom_thumb_4x6_tr
#define FONT_TITLE    u8g2_font_5x8_tr

#define SCREEN_W       128
#define SCREEN_H       64
#define HEADER_H       14
#define FOOTER_H       9
#define BODY_Y_START   22
#define LINE_H         8
#define BODY_X         2

uint8_t u8g2_stm32_spi_byte_cb(u8x8_t *u8x8, uint8_t msg,
                                uint8_t arg_int, void *arg_ptr)
{
    (void)u8x8;

    switch (msg) {
    case U8X8_MSG_BYTE_SEND:
        if (HAL_SPI_Transmit(&hspi2, (uint8_t *)arg_ptr, arg_int, 100) != HAL_OK) {
            return 0;
        }
        break;

    case U8X8_MSG_BYTE_INIT:
        break;

    case U8X8_MSG_BYTE_SET_DC:
        break;

    case U8X8_MSG_BYTE_START_TRANSFER:
        HAL_GPIO_WritePin(LCD_CS_PORT, LCD_CS_PIN, GPIO_PIN_SET);
        break;

    case U8X8_MSG_BYTE_END_TRANSFER:
        HAL_GPIO_WritePin(LCD_CS_PORT, LCD_CS_PIN, GPIO_PIN_RESET);
        break;

    default:
        return 0;
    }

    return 1;
}

uint8_t u8g2_stm32_gpio_and_delay_cb(u8x8_t *u8x8, uint8_t msg,
                                      uint8_t arg_int, void *arg_ptr)
{
    (void)u8x8;
    (void)arg_ptr;

    switch (msg) {
    case U8X8_MSG_GPIO_AND_DELAY_INIT:
        break;

    case U8X8_MSG_DELAY_MILLI:
        HAL_Delay(arg_int);
        break;

    case U8X8_MSG_DELAY_10MICRO:
        for (volatile uint32_t i = 0; i < ((uint32_t)arg_int * 120U); i++) {
            __NOP();
        }
        break;

    case U8X8_MSG_DELAY_100NANO:
        for (volatile uint32_t i = 0; i < ((uint32_t)arg_int * 2U); i++) {
            __NOP();
        }
        break;

    case U8X8_MSG_GPIO_CS:
        HAL_GPIO_WritePin(LCD_CS_PORT, LCD_CS_PIN,
                          arg_int ? GPIO_PIN_SET : GPIO_PIN_RESET);
        break;

    case U8X8_MSG_GPIO_RESET:
        HAL_GPIO_WritePin(LCD_RST_PORT, LCD_RST_PIN,
                          arg_int ? GPIO_PIN_SET : GPIO_PIN_RESET);
        break;

    default:
        return 0;
    }

    return 1;
}

void LCD_Init(u8g2_t *u8g2)
{
    HAL_GPIO_WritePin(LCD_CS_PORT, LCD_CS_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LCD_RST_PORT, LCD_RST_PIN, GPIO_PIN_RESET);
    HAL_Delay(50);
    HAL_GPIO_WritePin(LCD_RST_PORT, LCD_RST_PIN, GPIO_PIN_SET);
    HAL_Delay(100);

    u8g2_Setup_st7920_s_128x64_f(u8g2, U8G2_R0,
                                  u8g2_stm32_spi_byte_cb,
                                  u8g2_stm32_gpio_and_delay_cb);

    u8g2_InitDisplay(u8g2);
    u8g2_SetPowerSave(u8g2, 0);
    u8g2_ClearBuffer(u8g2);
    u8g2_SetFont(u8g2, FONT_BODY);
    u8g2_DrawStr(u8g2, 0, 10, "U8G2 SPI2 OK");
    u8g2_DrawStr(u8g2, 0, 24, "ST7920 128x64");
    u8g2_SendBuffer(u8g2);
    HAL_Delay(500);
}

static void draw_header(u8g2_t *u8g2, const uint8_t *icon,
                        const char *title, uint8_t page_num)
{
    char pg[6];

    u8g2_SetDrawColor(u8g2, 1);
    u8g2_DrawBox(u8g2, 0, 0, SCREEN_W, HEADER_H);

    u8g2_SetDrawColor(u8g2, 0);
    u8g2_DrawXBM(u8g2, 1, 1, ICON_W, ICON_H, icon);

    u8g2_SetFont(u8g2, FONT_TITLE);
    u8g2_DrawStr(u8g2, 13, 9, title);

    snprintf(pg, sizeof(pg), "%u/%u",
             (unsigned int)(page_num + 1U), (unsigned int)LCD_NUM_PAGES);
    u8g2_DrawStr(u8g2, SCREEN_W - 20, 9, pg);

    u8g2_SetDrawColor(u8g2, 1);
}

static void draw_footer(u8g2_t *u8g2, uint8_t page_num)
{
    uint8_t y = SCREEN_H - FOOTER_H;
    uint8_t seg_w = SCREEN_W / LCD_NUM_PAGES;

    u8g2_DrawHLine(u8g2, 0, y, SCREEN_W);

    for (uint8_t i = 0; i < LCD_NUM_PAGES; i++) {
        uint8_t x = (uint8_t)(i * seg_w);
        if (i == page_num) {
            u8g2_DrawBox(u8g2, x, y + 2, seg_w - 1, FOOTER_H - 3);
        } else {
            u8g2_DrawFrame(u8g2, x, y + 2, seg_w - 1, FOOTER_H - 3);
        }
    }

    u8g2_SetFont(u8g2, FONT_SMALL);
    u8g2_DrawStr(u8g2, 1, SCREEN_H - 1, "<");
    u8g2_DrawStr(u8g2, SCREEN_W - 5, SCREEN_H - 1, ">");
}

static void draw_field(u8g2_t *u8g2, uint8_t line,
                       const char *label, const char *value)
{
    uint8_t y = BODY_Y_START + line * LINE_H;

    u8g2_SetFont(u8g2, FONT_BODY);
    u8g2_DrawStr(u8g2, BODY_X, y, label);
    u8g2_DrawStr(u8g2, 48, y, value);
}

static void fmt_x10(char *buf, size_t sz, int16_t val_x10, const char *unit)
{
    int16_t ent = (int16_t)(val_x10 / 10);
    int16_t dec = (int16_t)(val_x10 % 10);

    if (dec < 0) {
        dec = (int16_t)-dec;
    }

    snprintf(buf, sz, "%+d.%d%s", ent, dec, unit);
}

static void fmt_ux10(char *buf, size_t sz, uint16_t val_x10, const char *unit)
{
    snprintf(buf, sz, "%u.%u%s",
             (unsigned int)(val_x10 / 10U),
             (unsigned int)(val_x10 % 10U),
             unit);
}

static const char *wind_compass(uint16_t deg)
{
    if (deg >= 337U || deg < 23U) {
        return "N";
    }
    if (deg < 68U) {
        return "NE";
    }
    if (deg < 113U) {
        return "E";
    }
    if (deg < 158U) {
        return "SE";
    }
    if (deg < 203U) {
        return "S";
    }
    if (deg < 248U) {
        return "SW";
    }
    if (deg < 293U) {
        return "W";
    }
    return "NW";
}

static const char *fix_str(uint8_t fix)
{
    switch (fix) {
    case 0U: return "NO";
    case 2U: return "2D";
    case 3U: return "3D";
    case 4U: return "RTK";
    case 5U: return "FLT";
    default: return "??";
    }
}

static void draw_page_gps(u8g2_t *u8g2, const GpsData_t *d)
{
    char buf[28];
    int32_t lat = d->lat_e7;
    int32_t lon = d->lon_e7;
    uint32_t abs_lat = (uint32_t)(lat < 0 ? -lat : lat);
    uint32_t abs_lon = (uint32_t)(lon < 0 ? -lon : lon);

    draw_header(u8g2, icon_gps, "GPS/MGRS", PAGE_GPS);

    snprintf(buf, sizeof(buf), "FIX:%s SAT:%02u",
             fix_str(d->fix), (unsigned int)d->sats);
    draw_field(u8g2, 0, "STAT", buf);

    u8g2_SetFont(u8g2, FONT_BODY);
    u8g2_DrawStr(u8g2, BODY_X, BODY_Y_START + 1 * LINE_H, "MGRS");
    u8g2_SetFont(u8g2, FONT_SMALL);
    u8g2_DrawStr(u8g2, 28, BODY_Y_START + 1 * LINE_H, d->mgrs);

    if (d->valid) {
        snprintf(buf, sizeof(buf), "%02u%c E%lu",
                 (unsigned int)d->zone,
                 d->band,
                 (unsigned long)d->east_m);
        draw_field(u8g2, 2, "UTM", buf);

        snprintf(buf, sizeof(buf), "N%lu", (unsigned long)d->north_m);
        draw_field(u8g2, 3, "UTM", buf);
    } else {
        snprintf(buf, sizeof(buf), "%lu.%04lu%c",
                 (unsigned long)(abs_lat / 10000000UL),
                 (unsigned long)((abs_lat % 10000000UL) / 1000UL),
                 lat >= 0 ? 'N' : 'S');
        draw_field(u8g2, 2, "LAT", buf);

        snprintf(buf, sizeof(buf), "%lu.%04lu%c",
                 (unsigned long)(abs_lon / 10000000UL),
                 (unsigned long)((abs_lon % 10000000UL) / 1000UL),
                 lon >= 0 ? 'E' : 'W');
        draw_field(u8g2, 3, "LON", buf);
    }

    snprintf(buf, sizeof(buf), "%ldm H:%u.%u",
             (long)(d->alt_cm / 100),
             (unsigned int)(d->hdop_x10 / 10U),
             (unsigned int)(d->hdop_x10 % 10U));
    draw_field(u8g2, 4, "ALT", buf);

    draw_footer(u8g2, PAGE_GPS);
}

static void draw_page_meteo(u8g2_t *u8g2, const MeteoData_t *d)
{
    char buf[22];

    draw_header(u8g2, icon_meteo, "METEO", PAGE_METEO);

    fmt_x10(buf, sizeof(buf), d->temp_air_x10, "C");
    draw_field(u8g2, 0, "T.AIR", buf);

    fmt_x10(buf, sizeof(buf), d->temp_pdr_x10, "C");
    draw_field(u8g2, 1, "T.PDR", buf);

    fmt_ux10(buf, sizeof(buf), d->wind_spd_x10, "km/h");
    draw_field(u8g2, 2, "VENT", buf);

    snprintf(buf, sizeof(buf), "%03u %s",
             (unsigned int)d->wind_dir, wind_compass(d->wind_dir));
    draw_field(u8g2, 3, "DIR", buf);

    snprintf(buf, sizeof(buf), "%uhPa %u%%",
             (unsigned int)d->pressure_hpa, (unsigned int)d->humidity);
    draw_field(u8g2, 4, "PRES", buf);

    draw_footer(u8g2, PAGE_METEO);
}

static void draw_page_ins(u8g2_t *u8g2, const InsData_t *d)
{
    char buf[18];
    int16_t azm = d->azm_x10 < 0 ? (int16_t)(3600 + d->azm_x10) : d->azm_x10;

    draw_header(u8g2, icon_ins, "INERTIEL", PAGE_INS);

    fmt_ux10(buf, sizeof(buf), (uint16_t)azm, "d");
    draw_field(u8g2, 0, "AZM", buf);

    fmt_x10(buf, sizeof(buf), d->elv_x10, "d");
    draw_field(u8g2, 1, "ELV", buf);

    fmt_x10(buf, sizeof(buf), d->git_x10, "d");
    draw_field(u8g2, 2, "GIT", buf);

    fmt_ux10(buf, sizeof(buf), d->cap_x10, "d");
    draw_field(u8g2, 3, "CAP", buf);

    draw_field(u8g2, 4, "QUAL", d->valid ? "OK" : "INIT");

    draw_footer(u8g2, PAGE_INS);
}

static void draw_page_v21(u8g2_t *u8g2, const VectorData_t *d)
{
    char buf[22];

    draw_header(u8g2, icon_v21, "VECT 21", PAGE_V21);

    if (!d->valid) {
        u8g2_SetFont(u8g2, FONT_BODY);
        u8g2_DrawStr(u8g2, 20, 35, "NO DATA");
        draw_footer(u8g2, PAGE_V21);
        return;
    }

    snprintf(buf, sizeof(buf), "%um", (unsigned int)d->range_m);
    draw_field(u8g2, 0, "RNG", buf);

    fmt_x10(buf, sizeof(buf), d->azm_x10, "d");
    draw_field(u8g2, 1, "AZM", buf);

    fmt_x10(buf, sizeof(buf), d->elv_x10, "d");
    draw_field(u8g2, 2, "ELV", buf);

    u8g2_SetFont(u8g2, FONT_BODY);
    u8g2_DrawStr(u8g2, BODY_X, BODY_Y_START + 3 * LINE_H, "TGT");
    u8g2_SetFont(u8g2, FONT_SMALL);
    u8g2_DrawStr(u8g2, 22, BODY_Y_START + 3 * LINE_H, d->mgrs_tgt);

    draw_footer(u8g2, PAGE_V21);
}

static void draw_page_tir(u8g2_t *u8g2, const TirData_t *d)
{
    char buf[22];

    draw_header(u8g2, icon_tir, "TIR/FC", PAGE_TIR);

    snprintf(buf, sizeof(buf), "%03u", (unsigned int)d->nb_tirs);
    draw_field(u8g2, 0, "NB.T", buf);

    snprintf(buf, sizeof(buf), "%u", (unsigned int)d->charge);
    draw_field(u8g2, 1, "CHRG", buf);

    snprintf(buf, sizeof(buf), "%+dmil", (int)d->hausse_mil);
    draw_field(u8g2, 2, "HAUS", buf);

    snprintf(buf, sizeof(buf), "%+dmil", (int)d->derive_mil);
    draw_field(u8g2, 3, "DERV", buf);

    u8g2_SetFont(u8g2, FONT_BODY);
    u8g2_DrawStr(u8g2, BODY_X, BODY_Y_START + 4 * LINE_H, "TGT");
    u8g2_SetFont(u8g2, FONT_SMALL);
    u8g2_DrawStr(u8g2, 22, BODY_Y_START + 4 * LINE_H, d->mgrs_tgt);

    draw_footer(u8g2, PAGE_TIR);
}

static void draw_page_sys(u8g2_t *u8g2, const SysData_t *d)
{
    char buf[22];
    uint32_t s = d->uptime_s;
    uint32_t h = s / 3600UL;
    uint32_t m = (s % 3600UL) / 60UL;
    uint32_t sec = s % 60UL;

    draw_header(u8g2, icon_sys, "SYSTEME", PAGE_SYS);

    snprintf(buf, sizeof(buf), "%s %u.%ukB/s",
             d->rtcm_ok ? "OK" : "KO",
             (unsigned int)(d->rtcm_kbps_x10 / 10U),
             (unsigned int)(d->rtcm_kbps_x10 % 10U));
    draw_field(u8g2, 0, "RTCM", buf);

    draw_field(u8g2, 1, "RADIO", d->radio_ok ? "OK" : "KO");

    snprintf(buf, sizeof(buf), "%u.%uV",
             (unsigned int)(d->bat_mv / 1000U),
             (unsigned int)((d->bat_mv % 1000U) / 100U));
    draw_field(u8g2, 2, "BAT", buf);

    snprintf(buf, sizeof(buf), "%02lu:%02lu:%02lu",
             (unsigned long)h, (unsigned long)m, (unsigned long)sec);
    draw_field(u8g2, 3, "UP", buf);

    draw_field(u8g2, 4, "VER", "1.0.0");

    draw_footer(u8g2, PAGE_SYS);
}

void LCD_DrawPage(u8g2_t *u8g2, MenuPage_t page,
                  const GpsData_t *gps,
                  const MeteoData_t *meteo,
                  const InsData_t *ins,
                  const VectorData_t *v21,
                  const TirData_t *tir,
                  const SysData_t *sys)
{
    u8g2_ClearBuffer(u8g2);

    switch (page) {
    case PAGE_GPS:
        draw_page_gps(u8g2, gps);
        break;
    case PAGE_METEO:
        draw_page_meteo(u8g2, meteo);
        break;
    case PAGE_INS:
        draw_page_ins(u8g2, ins);
        break;
    case PAGE_V21:
        draw_page_v21(u8g2, v21);
        break;
    case PAGE_TIR:
        draw_page_tir(u8g2, tir);
        break;
    case PAGE_SYS:
        draw_page_sys(u8g2, sys);
        break;
    default:
        draw_page_gps(u8g2, gps);
        break;
    }

    u8g2_SendBuffer(u8g2);
}
