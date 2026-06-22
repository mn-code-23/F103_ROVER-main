/* uart_secure_send.h — Émission sécurisée UART (F103)
 * AES-128-CTR + HMAC-SHA256 + CRC16
 */
#ifndef UART_SECURE_SEND_H
#define UART_SECURE_SEND_H

#include <stdint.h>

/* ── Types de messages ROVER ─────────────────────────────── */
#define SEC_MSG_METEO    0x01  /* #METEO;ambiante=...           */
#define SEC_MSG_IMU      0x02  /* #IMU;gite=...                 */
#define SEC_MSG_GPS      0x03  /* #GPS;fix=...                  */
#define SEC_MSG_V21      0x04  /* #V21;distance_m=...           */
#define SEC_MSG_RTCM_FRAG 0x05 /* Fragment RTCM (BASE seulement)*/
#define SEC_MSG_TC       0x06  /* #TC;thermocouple=...          */
#define SEC_CMD_TEXT     0x10  /* Commandes WL5MOC → F103       */

/* ── API ─────────────────────────────────────────────────── */

/**
 * Émet une trame ASCII sécurisée sur USART2.
 * @param type    Type de message (SEC_MSG_*)
 * @param ascii   Chaîne ASCII (trame capteur complète avec \r\n)
 * @param len     Longueur (0 = calculer avec strlen)
 */
void UART_SecureSend(uint8_t type, const char *ascii, uint16_t len);

/**
 * Émet des données binaires sécurisées sur USART2.
 * Utilisé pour les fragments RTCM (BASE) ou tout payload binaire.
 * @param type    Type de message (SEC_MSG_RTCM_FRAG etc.)
 * @param data    Données binaires
 * @param len     Longueur en octets
 */
void UART_SecureSendBin(uint8_t type, const uint8_t *data, uint16_t len);

#endif /* UART_SECURE_SEND_H */
