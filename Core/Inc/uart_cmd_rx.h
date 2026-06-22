/* uart_cmd_rx.h — Réception commandes WL5MOC → F103 (Nouveau)
 * Reçoit des trames sécurisées type 0x10 sur USART2 RX (PA3)
 * Déchiffre et transmet la commande texte à l'ESP32 via USART3
 */
#ifndef UART_CMD_RX_H
#define UART_CMD_RX_H

#include <stdint.h>

/**
 * Initialiser la FSM de réception.
 * Appeler une seule fois dans main() avant HAL_UART_Receive_IT.
 */
void CmdRx_Init(void);

/**
 * Démarre la réception IT USART2 (appeler après CmdRx_Init).
 */
void CmdRx_Start(void);

/**
 * Alimenter la FSM avec un octet reçu.
 * Appeler depuis HAL_UART_RxCpltCallback pour USART2.
 */
void CmdRx_Feed(uint8_t byte);

extern uint8_t s_cmd_rx_byte;

#endif /* UART_CMD_RX_H */

///* uart_cmd_rx.h — Réception commandes WL5MOC → F103 (sans chiffrement)
// * Format : [0xAA][TYPE][LEN][DATA][CRC16_H][CRC16_L][0x55]
// * TYPE 0x07 = RTCM → ZED-F9P (UART4)
// * TYPE 0x10 = CMD  → ESP32  (USART3)
// */
//#ifndef UART_CMD_RX_H
//#define UART_CMD_RX_H
//
//#include <stdint.h>
//
//typedef struct {
//    /* Compteurs généraux */
//    uint32_t bytes_raw;       /* octets bruts reçus sur USART2          */
//    uint32_t frames_ok;       /* trames complètes et valides             */
//    uint32_t rtcm_ok;         /* trames RTCM (0x07) acceptées            */
//    uint32_t rtcm_bytes_fwd;  /* octets RTCM transmis au ZED-F9P         */
//    uint32_t cmd_ok;          /* trames commande texte (0x10) acceptées  */
//    /* Compteurs d'erreurs */
//    uint32_t err_crc;         /* erreurs CRC16                           */
//    uint32_t err_type;        /* TYPE inconnu reçu après SOF             */
//    uint32_t err_len;         /* LEN invalide (0 ou > 192)               */
//    /* Diagnostic CRC : valeurs de la dernière erreur */
//    uint16_t last_crc_calc;   /* CRC calculé par le F103                 */
//    uint16_t last_crc_recv;   /* CRC reçu                                */
//    uint8_t  last_enc_len;    /* LEN de la dernière trame en erreur      */
//    /* Capture des 16 premiers octets bruts — diagnostic format de trame */
//    uint8_t  raw_cap[16];     /* octets tels que reçus sur PA3           */
//    uint8_t  raw_cap_len;     /* 0..16, figé à 16 une fois plein         */
//    /* Champs conservés pour compatibilité main.c (toujours 0)           */
//    uint32_t err_hmac;
//    uint32_t err_replay;
//} CmdRxStats_t;
//
//void CmdRx_Init(void);
//void CmdRx_Start(void);
//void CmdRx_Feed(uint8_t byte);
//const CmdRxStats_t *CmdRx_GetStats(void);
//
//extern uint8_t s_cmd_rx_byte;
//
//#endif /* UART_CMD_RX_H */
