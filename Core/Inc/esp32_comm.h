/* esp32_comm.h — Communication F103 ↔ ESP32 via USART3
 *
 * USART3 TX (PD8) → ESP32 RX : commandes texte (depuis plateforme)
 * USART3 RX (PD9) ← ESP32 TX : réponses optionnelles (futur)
 */
#ifndef ESP32_COMM_H
#define ESP32_COMM_H

#include <stdint.h>

/**
 * Initialise la communication ESP32.
 * Appeler après MX_USART3_UART_Init().
 */
//void ESP32_Init(void);

/**
 * Envoie une commande texte à l'ESP32 via USART3.
 * @param cmd  Chaîne de commande (sans \r\n ajouté automatiquement)
 * @param len  Longueur de la commande
 */
void ESP32_Send(const char *cmd, uint16_t len);

void ESP32_Printf(const char *fmt, ...);

#endif /* ESP32_COMM_H */
