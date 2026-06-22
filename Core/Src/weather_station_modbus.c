#include "weather_station_modbus.h"

#include <stdio.h>
#include <string.h>

#define WEATHER_MODBUS_FC_READ_HOLDING 0x03U
#define WEATHER_REG_REALTIME_START     0x0009U
#define WEATHER_REG_BASIC_COUNT        5U
#define WEATHER_REG_EXTENDED_COUNT     8U
#define WEATHER_REG_AVG_WIND_START     0x0015U
#define WEATHER_REG_AVG_WIND_COUNT     2U
#define WEATHER_REG_MAX_READ_COUNT     WEATHER_REG_EXTENDED_COUNT

static WeatherStationConfig g_config;
static uint8_t g_initialized;

static uint16_t modbus_crc16(const uint8_t *data, uint16_t length);
static WeatherStatus modbus_read_holding_registers(uint16_t start,
                                                   uint16_t count,
                                                   uint16_t *out_registers);
static void decode_basic_realtime(const uint16_t *regs,
                                  WeatherStationData *out);
static void decode_extended_realtime(const uint16_t *regs,
                                     WeatherStationData *out);
static void rs485_set_tx(void);
static void rs485_set_rx(void);
static void modbus_clear_rx(void);

static uint16_t modbus_crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;

    for (uint16_t i = 0U; i < length; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x0001U) != 0U) {
                crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
            } else {
                crc >>= 1U;
            }
        }
    }

    return crc;
}

static void rs485_set_tx(void)
{
    if (g_config.nre_port != NULL) {
        HAL_GPIO_WritePin(g_config.nre_port, g_config.nre_pin, GPIO_PIN_SET);
    }
    if (g_config.de_port != NULL) {
        HAL_GPIO_WritePin(g_config.de_port, g_config.de_pin, GPIO_PIN_SET);
    }
}

static void rs485_set_rx(void)
{
    if (g_config.de_port != NULL) {
        HAL_GPIO_WritePin(g_config.de_port, g_config.de_pin, GPIO_PIN_RESET);
    }
    if (g_config.nre_port != NULL) {
        HAL_GPIO_WritePin(g_config.nre_port, g_config.nre_pin, GPIO_PIN_RESET);
    }
}

static void modbus_clear_rx(void)
{
    if (!g_initialized || (g_config.modbus_uart == NULL)) {
        return;
    }

    __HAL_UART_CLEAR_OREFLAG(g_config.modbus_uart);
    __HAL_UART_CLEAR_FEFLAG(g_config.modbus_uart);
    __HAL_UART_CLEAR_NEFLAG(g_config.modbus_uart);
    while (__HAL_UART_GET_FLAG(g_config.modbus_uart, UART_FLAG_RXNE)
           != RESET) {
        __HAL_UART_FLUSH_DRREGISTER(g_config.modbus_uart);
    }
}

static WeatherStatus modbus_read_holding_registers(uint16_t start,
                                                   uint16_t count,
                                                   uint16_t *out_registers)
{
    uint8_t request[8];
    uint8_t response[3U + (2U * WEATHER_REG_MAX_READ_COUNT) + 2U];
    uint16_t expected_len;
    uint16_t crc;
    HAL_StatusTypeDef rx_status;

    if (!g_initialized) {
        return WEATHER_STATUS_NOT_INITIALIZED;
    }
    if ((out_registers == NULL) || (count == 0U)
        || (count > WEATHER_REG_MAX_READ_COUNT)) {
        return WEATHER_STATUS_BAD_ARGUMENT;
    }

    expected_len = (uint16_t)(3U + (2U * count) + 2U);
    memset(response, 0, sizeof(response));

    request[0] = g_config.slave_id;
    request[1] = WEATHER_MODBUS_FC_READ_HOLDING;
    request[2] = (uint8_t)(start >> 8U);
    request[3] = (uint8_t)(start & 0xFFU);
    request[4] = (uint8_t)(count >> 8U);
    request[5] = (uint8_t)(count & 0xFFU);
    crc = modbus_crc16(request, 6U);
    request[6] = (uint8_t)(crc & 0xFFU);
    request[7] = (uint8_t)(crc >> 8U);

    modbus_clear_rx();
    rs485_set_tx();
    if (g_config.turnaround_delay_ms > 0U) {
        HAL_Delay(g_config.turnaround_delay_ms);
    }

    if (HAL_UART_Transmit(g_config.modbus_uart, request, sizeof(request),
                          100U) != HAL_OK) {
        rs485_set_rx();
        return WEATHER_STATUS_TX_FAILED;
    }
    while (__HAL_UART_GET_FLAG(g_config.modbus_uart, UART_FLAG_TC)
           == RESET) {
    }
    rs485_set_rx();

    rx_status = HAL_UART_Receive(g_config.modbus_uart, response,
                                 expected_len, g_config.rx_timeout_ms);
    if (rx_status == HAL_TIMEOUT) {
        return WEATHER_STATUS_TIMEOUT;
    }
    if (rx_status != HAL_OK) {
        return WEATHER_STATUS_RX_FAILED;
    }

    crc = modbus_crc16(response, (uint16_t)(expected_len - 2U));
    if ((response[expected_len - 2U] != (uint8_t)(crc & 0xFFU))
        || (response[expected_len - 1U] != (uint8_t)(crc >> 8U))) {
        return WEATHER_STATUS_BAD_CRC;
    }

    if (response[0] != g_config.slave_id) {
        return WEATHER_STATUS_BAD_FRAME;
    }
    if ((response[1] & 0x80U) != 0U) {
        return WEATHER_STATUS_MODBUS_EXCEPTION;
    }
    if ((response[1] != WEATHER_MODBUS_FC_READ_HOLDING)
        || (response[2] != (uint8_t)(2U * count))) {
        return WEATHER_STATUS_BAD_FRAME;
    }

    for (uint16_t i = 0U; i < count; i++) {
        out_registers[i] =
            (uint16_t)(((uint16_t)response[3U + (2U * i)] << 8U)
                       | response[4U + (2U * i)]);
    }

    return WEATHER_STATUS_OK;
}

static void decode_basic_realtime(const uint16_t *regs,
                                  WeatherStationData *out)
{
    out->raw_temperature = regs[0];
    out->raw_humidity = regs[1];
    out->raw_pressure = regs[2];
    out->raw_wind_speed = regs[3];
    out->raw_wind_direction = regs[4];

    out->temperature_c_x100 = (int16_t)((int32_t)regs[0] - 4000);
    out->humidity_pct_x100 = regs[1];
    out->pressure_hpa_x10 = regs[2];
    out->wind_speed_m_s_x100 = regs[3];
    out->wind_direction_deg_x10 = regs[4];
}

static void decode_extended_realtime(const uint16_t *regs,
                                     WeatherStationData *out)
{
    decode_basic_realtime(regs, out);

    out->raw_rainfall = regs[5];
    out->raw_total_radiation = regs[6];
    out->raw_illumination = regs[7];

    out->rainfall_mm_x100 = regs[5];
    out->total_radiation_w_m2 = regs[6];
    out->illumination_klux_x100 = regs[7];
}

void WeatherStation_Init(const WeatherStationConfig *config)
{
    if ((config == NULL) || (config->modbus_uart == NULL)) {
        g_initialized = 0U;
        return;
    }

    g_config = *config;
    if (g_config.slave_id == 0U) {
        g_config.slave_id = 0xFFU;
    }
    if (g_config.rx_timeout_ms == 0U) {
        g_config.rx_timeout_ms = 500U;
    }

    g_initialized = 1U;
    rs485_set_rx();
}

WeatherStatus WeatherStation_ReadRealtime(WeatherStationData *out)
{
    uint16_t regs[WEATHER_REG_BASIC_COUNT];
    WeatherStatus status;

    if (out == NULL) {
        return WEATHER_STATUS_BAD_ARGUMENT;
    }

    memset(out, 0, sizeof(*out));
    status = modbus_read_holding_registers(WEATHER_REG_REALTIME_START,
                                           WEATHER_REG_BASIC_COUNT, regs);
    if (status != WEATHER_STATUS_OK) {
        return status;
    }

    decode_basic_realtime(regs, out);
    return WEATHER_STATUS_OK;
}

WeatherStatus WeatherStation_ReadRealtimeExtended(WeatherStationData *out)
{
    uint16_t regs[WEATHER_REG_EXTENDED_COUNT];
    WeatherStatus status;

    if (out == NULL) {
        return WEATHER_STATUS_BAD_ARGUMENT;
    }

    memset(out, 0, sizeof(*out));
    status = modbus_read_holding_registers(WEATHER_REG_REALTIME_START,
                                           WEATHER_REG_EXTENDED_COUNT, regs);
    if (status != WEATHER_STATUS_OK) {
        return status;
    }

    decode_extended_realtime(regs, out);
    return WEATHER_STATUS_OK;
}

WeatherStatus WeatherStation_ReadRealtimeAndAverage(WeatherStationData *out)
{
    uint16_t avg_regs[WEATHER_REG_AVG_WIND_COUNT];
    WeatherStatus status;

    status = WeatherStation_ReadRealtime(out);
    if (status != WEATHER_STATUS_OK) {
        return status;
    }

    status = modbus_read_holding_registers(WEATHER_REG_AVG_WIND_START,
                                           WEATHER_REG_AVG_WIND_COUNT,
                                           avg_regs);
    if (status != WEATHER_STATUS_OK) {
        return status;
    }

    out->raw_average_wind_speed = avg_regs[0];
    out->raw_average_wind_direction = avg_regs[1];
    out->average_wind_speed_m_s_x100 = avg_regs[0];
    out->average_wind_direction_deg_x10 = avg_regs[1];
    out->has_average_wind = 1U;

    return WEATHER_STATUS_OK;
}

const char *WeatherStation_StatusText(WeatherStatus status)
{
    switch (status) {
    case WEATHER_STATUS_OK:
        return "OK";
    case WEATHER_STATUS_NOT_INITIALIZED:
        return "module non initialise";
    case WEATHER_STATUS_BAD_ARGUMENT:
        return "argument invalide";
    case WEATHER_STATUS_TX_FAILED:
        return "echec TX USART1";
    case WEATHER_STATUS_RX_FAILED:
        return "echec RX USART1";
    case WEATHER_STATUS_TIMEOUT:
        return "timeout station";
    case WEATHER_STATUS_BAD_CRC:
        return "CRC Modbus invalide";
    case WEATHER_STATUS_BAD_FRAME:
        return "trame Modbus invalide";
    case WEATHER_STATUS_MODBUS_EXCEPTION:
        return "exception Modbus";
    default:
        return "erreur inconnue";
    }
}

void WeatherStation_DebugPrint(const WeatherStationData *data)
{
    if (data == NULL) {
        return;
    }

    printf("Temp: %ld.%02lu C\r\n",
           (long)(data->temperature_c_x100 / 100),
           (unsigned long)(data->temperature_c_x100 < 0
                               ? -(data->temperature_c_x100 % 100)
                               : (data->temperature_c_x100 % 100)));
    printf("Hum: %lu.%02lu %%RH\r\n",
           (unsigned long)(data->humidity_pct_x100 / 100U),
           (unsigned long)(data->humidity_pct_x100 % 100U));
    printf("Pressure: %lu.%01lu hPa\r\n",
           (unsigned long)(data->pressure_hpa_x10 / 10U),
           (unsigned long)(data->pressure_hpa_x10 % 10U));
    printf("Wind speed: %lu.%02lu m/s\r\n",
           (unsigned long)(data->wind_speed_m_s_x100 / 100U),
           (unsigned long)(data->wind_speed_m_s_x100 % 100U));
    printf("Wind dir: %lu.%01lu deg\r\n",
           (unsigned long)(data->wind_direction_deg_x10 / 10U),
           (unsigned long)(data->wind_direction_deg_x10 % 10U));
}
