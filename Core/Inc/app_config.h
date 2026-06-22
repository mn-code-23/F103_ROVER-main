#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/*
 * Enable/disable hardware inputs.
 * Set to 1 when the equipment is connected, 0 to keep its values at zero.
 */
#define APP_MODE_IMU_ONLY             1

#define APP_ENABLE_GPS_UART4          1
#define APP_ENABLE_MAX31855           1
#define APP_MAX31855_SOFT_SPI         0
#define APP_MAX31855_ABS_TEMP         1
#define APP_ENABLE_T9602              0

/*
 * USART1 can be used by only one equipment at a time.
 * IMU mode:        115200 8N1, DMA RX, text lines from inertial unit.
 * Weather RS485:  9600 8N1, Modbus RTU via ADM3491/MAX485 direction GPIO.
 */
#define APP_USART1_MODE_IMU           1
#define APP_USART1_MODE_WEATHER_RS485 0

#define APP_ENABLE_IMU_USART1         APP_USART1_MODE_IMU
#define APP_ENABLE_WEATHER_STATION    APP_USART1_MODE_WEATHER_RS485

/*
 * UART5 can be used by only one RS232 equipment at a time.
 */
#define APP_ENABLE_UART5_VECTOR21     0
#define APP_ENABLE_UART5_RS232_METEO  0

#define APP_ENABLE_USART2_OUTPUT      0    /* desactiver plain text USART2 */
#define APP_ENABLE_USART3_OUTPUT      1
#define APP_ENABLE_USART2_RTCM_OUT    0
#define APP_ENABLE_USART3_RTCM_OUT    0
#define APP_ENABLE_DEBUG_OUTPUT       0

#define APP_UART_POLL_BURST           512U
#define APP_LCD_UPDATE_MS             500U
#define APP_SENSOR_UPDATE_MS          500U
#define APP_OUTPUT_UPDATE_MS          200U

#if APP_ENABLE_UART5_VECTOR21 && APP_ENABLE_UART5_RS232_METEO
#error "UART5 cannot be used for VECTOR21 and RS232 meteo at the same time"
#endif

#if APP_USART1_MODE_IMU && APP_USART1_MODE_WEATHER_RS485
#error "USART1 cannot be used for IMU and RS485 weather station at the same time"
#endif

#endif /* APP_CONFIG_H */
