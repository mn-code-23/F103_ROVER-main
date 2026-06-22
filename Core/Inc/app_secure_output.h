/* app_secure_output.h — Pont App_DebugTx → UART sécurisé (F103)
 *
 * Ce module intercepte les lignes de capteurs produites par App_DebugTx
 * et les route vers UART_SecureSend() sur USART2 (vers WL5MOC).
 *
 * Mapping type de message :
 *   #METEO;...     → SEC_MSG_METEO  (0x01)
 *   #IMU;...       → SEC_MSG_IMU    (0x02)
 *   #GPS;...       → SEC_MSG_GPS    (0x03)
 *   #V21;...       → SEC_MSG_V21    (0x04)
 *   #TC;...        → SEC_MSG_TC     (0x06)
 *   autres (#GPS_WAIT, #IMU_WAIT...) → ignorés
 */
#ifndef APP_SECURE_OUTPUT_H
#define APP_SECURE_OUTPUT_H

/**
 * Initialiser le module (réinitialise les compteurs).
 * Appeler une fois dans App_InitModules().
 */
void AppSecureOutput_Init(void);

/**
 * Analyser une ligne produite par App_DebugTx et l'envoyer
 * sécurisée sur USART2 si c'est une trame capteur reconnue.
 *
 * @param line  Ligne ASCII complète avec \r\n (ex: "#METEO;...")
 *
 * Note : les lignes non-capteurs (#GPS_WAIT, messages debug sans #)
 *        sont silencieusement ignorées.
 */
void AppSecureOutput_Send(const char *line);

#endif /* APP_SECURE_OUTPUT_H */
