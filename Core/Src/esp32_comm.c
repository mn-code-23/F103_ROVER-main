/* esp32_comm.c — Transmission commandes vers ESP32 (F103)
 * USART3 TX (PD8 ou PB10) → ESP32 UART RX
 * USART3 est aussi utilisé pour le debug terminal (partagé)
 */
#include "esp32_comm.h"
#include "main.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

void ESP32_Send(const char *cmd, uint16_t len)
{
    if (cmd == NULL || len == 0U) return;

    /* Émettre la commande */
    HAL_UART_Transmit(&huart3, (uint8_t*)cmd, len, 500U);

    /* Ajouter \r\n si absent */
    if (len < 2U || cmd[len-1] != '\n') {
        const char *crlf = "\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t*)crlf, 2U, 100U);
    }
}

void ESP32_Printf(const char *fmt, ...)
{
    char buf[256];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (n > 0) {
        HAL_UART_Transmit(&huart3, (uint8_t*)buf, (uint16_t)n, 500U);
    }
}
