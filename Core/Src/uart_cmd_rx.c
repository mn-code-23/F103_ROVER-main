/* uart_cmd_rx.c — Réception commandes WL5MOC → F103 (Nouveau)
 *
 * Flux : WL5MOC USART1 TX (PA9) → F103 USART2 RX (PA3)
 *        Trame sécurisée type 0x10 (SEC_CMD_TEXT)
 *        F103 déchiffre → transmet texte brut à l'ESP32 via USART3
 *        F103 affiche également sur USART3 debug
 *
 * Bibliothèque crypto : (aes.h / sha256.h)
 */
#include "uart_cmd_rx.h"
#include "uart_security_keys.h"
#include "aes.h"
#include "sha256_sw.h"
#include "esp32_comm.h"
#include "main.h"
#include <string.h>
#include <stdio.h>

extern UART_HandleTypeDef huart4;

/* ── Constantes ──────────────────────────────────────────── */
#define SEC_CMD_TEXT    0x10U
#define SEC_MSG_RTCM_DL    0x07U   /* ← NOUVEAU */
#define MAX_ENC_LEN     192U
#define HMAC_SIZE       8U

/* ── Machine à états ─────────────────────────────────────── */
typedef enum {
    ST_WAIT_SOF = 0,
    ST_WAIT_TYPE,
    ST_WAIT_SEQ,         /* 4 octets */
    ST_WAIT_ENC_LEN,
    ST_WAIT_PAYLOAD,
    ST_WAIT_HMAC,
    ST_WAIT_CRC_H,
    ST_WAIT_CRC_L,
    ST_WAIT_EOF
} CmdRxState_t;

/* ── Contexte ────────────────────────────────────────────── */
uint8_t             s_cmd_rx_byte = 0U;   /* tampon DMA octet USART2 */
static CmdRxState_t s_state     = ST_WAIT_SOF;
static uint8_t      s_type      = 0U;
static uint32_t     s_seq       = 0UL;
static uint8_t      s_enc_len   = 0U;
static uint8_t      s_cipher[MAX_ENC_LEN];
static uint8_t      s_hmac[HMAC_SIZE];
static uint8_t      s_crc_h     = 0U;
static uint8_t      s_sub_idx   = 0U;
static uint8_t      s_frame[8U + MAX_ENC_LEN + HMAC_SIZE];
static uint16_t     s_frame_idx = 0U;
static uint32_t     s_last_seq  = 0UL;  /* anti-rejeu commandes */

/* ── CRC16/CCITT-FALSE ───────────────────────────────────── */
static uint16_t crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0U; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++)
            crc = (crc & 0x8000U) ? (crc << 1) ^ 0x1021U : (crc << 1);
    }
    return crc;
}

/* ── HMAC-SHA256 tronqué 8 octets (B-Con) ───────────────── */
static void hmac_sha256_8(const uint8_t *key,  uint32_t key_len,
                           const uint8_t *data, uint32_t data_len,
                           uint8_t        out[8])
{
    uint8_t    k_ipad[64], k_opad[64];
    uint8_t    inner[32],  outer[32];
    SHA256_CTX ctx;

    memset(k_ipad, 0x36, 64);
    memset(k_opad, 0x5c, 64);
    for (uint32_t i = 0U; i < key_len && i < 64U; i++) {
        k_ipad[i] ^= key[i];
        k_opad[i] ^= key[i];
    }

    sha256_init(&ctx);
    sha256_update(&ctx, k_ipad, 64);
    sha256_update(&ctx, data,   data_len);
    sha256_final(&ctx, inner);

    sha256_init(&ctx);
    sha256_update(&ctx, k_opad, 64);
    sha256_update(&ctx, inner,  32);
    sha256_final(&ctx, outer);

    memcpy(out, outer, 8);
}

/* ── AES-128-CTR avec API ST ─────────────────────────── */
static void aes128_ctr(const uint8_t *key,
                       const uint8_t *iv,
                       const uint8_t *input,
                       uint8_t       *output,
                       uint32_t       length) {
    aes_context ctx;
    uint8_t     ctr[16], ks[16];
    uint32_t    counter = 0;

    aes_set_key(key, 16, &ctx);
    memcpy(ctr, iv, 16);

    for (uint32_t i = 0; i < length; i++) {
        if (i % 16 == 0) {
            ctr[12] = (uint8_t)(counter >> 24);
            ctr[13] = (uint8_t)(counter >> 16);
            ctr[14] = (uint8_t)(counter >>  8);
            ctr[15] = (uint8_t)(counter);
            aes_encrypt(ctr, ks, &ctx);
            counter++;
        }
        output[i] = input[i] ^ ks[i % 16];
    }
}

/* ── Traitement trame commande ───────────────────────────── */
static void process_cmd(void)
{
    /* 1. Reconstruire buffer authentifié */
    uint8_t auth[206];
    uint8_t auth_len = 0U;
    auth[auth_len++] = s_type;
    auth[auth_len++] = (uint8_t)(s_seq >> 24);
    auth[auth_len++] = (uint8_t)(s_seq >> 16);
    auth[auth_len++] = (uint8_t)(s_seq >>  8);
    auth[auth_len++] = (uint8_t)(s_seq);
    auth[auth_len++] = s_enc_len;
    memcpy(auth + auth_len, s_cipher, s_enc_len);
    auth_len = (uint8_t)(auth_len + s_enc_len);

    /* 2. Vérifier HMAC */
    uint8_t hmac_calc[8];
    hmac_sha256_8(UART_HMAC_KEY, 16U, auth, auth_len, hmac_calc);
    if (memcmp(hmac_calc, s_hmac, 8) != 0) {
        const char *msg = "[CMD] HMAC FAIL\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t*)msg, (uint16_t)strlen(msg), 200U);
        return;
    }

    /* 3. Anti-rejeu */
    if (s_seq <= s_last_seq) {
        const char *msg = "[CMD] REPLAY\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t*)msg, (uint16_t)strlen(msg), 200U);
        return;
    }
    s_last_seq = s_seq;

    /* 4. Déchiffrer AES-128-CTR */
    uint8_t iv[16] = {0};
    iv[0] = s_type;
    iv[1] = (uint8_t)(s_seq >> 24);
    iv[2] = (uint8_t)(s_seq >> 16);
    iv[3] = (uint8_t)(s_seq >>  8);
    iv[4] = (uint8_t)(s_seq);

    uint8_t plain[MAX_ENC_LEN + 1U];
    aes128_ctr(UART_AES_KEY, iv, s_cipher, plain, s_enc_len);
    plain[s_enc_len] = '\0';

    /* Dispatcher selon le type */
        if (s_type == SEC_MSG_RTCM_DL) {
            /* ── Correction RTCM binaire ───────────────────── */

            /* 1. Log debug */
            char log[64];
            snprintf(log, sizeof(log),
                     "[RTCM_DL] %u octets reçus → F9P + ESP32\r\n",
                     (unsigned int)s_enc_len);
            HAL_UART_Transmit(&huart3, (uint8_t*)log,
                              (uint16_t)strlen(log), 200U);

            /* 2. Injecter dans ZED-F9P sur UART4 TX (PC10)
                  → le rover obtient le fix RTK */
            HAL_UART_Transmit(&huart4, plain, s_enc_len, 500U);

        } else if (s_type == SEC_CMD_TEXT) {
            /* ── Commande texte (existant) ─────────────────── */
            plain[s_enc_len] = '\0';

            char log[220];
            snprintf(log, sizeof(log),
                     "[CMD→ESP32] %s\r\n", (char*)plain);
            HAL_UART_Transmit(&huart3, (uint8_t*)log,
                              (uint16_t)strlen(log), 200U);

            uint16_t cmd_len = (uint16_t)strlen((char*)plain);
            if (cmd_len > 0U) {
                ESP32_Send((const char*)plain, cmd_len);
            }
        }
}

/* ── Reset FSM ───────────────────────────────────────────── */
static void reset_fsm(void)
{
    s_state     = ST_WAIT_SOF;
    s_sub_idx   = 0U;
    s_frame_idx = 0U;
    s_seq       = 0UL;
    s_enc_len   = 0U;
    memset(s_cipher, 0, sizeof(s_cipher));
    memset(s_hmac,   0, sizeof(s_hmac));
}

/* ── API publique ────────────────────────────────────────── */

void CmdRx_Init(void)
{
    reset_fsm();
    s_last_seq = 0UL;
}

void CmdRx_Start(void)
{
    HAL_UART_Receive_IT(&huart2, &s_cmd_rx_byte, 1U);
}

void CmdRx_Feed(uint8_t byte)
{
    /* Stocker dans frame buffer sauf SOF */
    if (s_state != ST_WAIT_SOF) {
        if (s_frame_idx < (uint16_t)sizeof(s_frame))
            s_frame[s_frame_idx++] = byte;
    }

    switch (s_state) {

    case ST_WAIT_SOF:
        if (byte == 0xAAU) {
            reset_fsm();
            s_frame[s_frame_idx++] = byte;
            s_state = ST_WAIT_TYPE;
        }
        break;

    case ST_WAIT_TYPE:
        s_type = byte;
        /* Accepter commandes texte (0x10) ET RTCM binaire (0x07) */
        if (s_type != SEC_CMD_TEXT && s_type != SEC_MSG_RTCM_DL) {
            reset_fsm();  /* ignorer tous les types sauf 0x10 */
        } else {
            s_state   = ST_WAIT_SEQ;
            s_sub_idx = 0U;
        }
        break;

    case ST_WAIT_SEQ:
        s_seq = (s_seq << 8) | byte;
        s_sub_idx++;
        if (s_sub_idx == 4U)
            s_state = ST_WAIT_ENC_LEN;
        break;

    case ST_WAIT_ENC_LEN:
        s_enc_len = byte;
        if (s_enc_len == 0U || s_enc_len > MAX_ENC_LEN) {
            reset_fsm();
        } else {
            s_sub_idx = 0U;
            s_state   = ST_WAIT_PAYLOAD;
        }
        break;

    case ST_WAIT_PAYLOAD:
        s_cipher[s_sub_idx++] = byte;
        if (s_sub_idx == s_enc_len) {
            s_sub_idx = 0U;
            s_state   = ST_WAIT_HMAC;
        }
        break;

    case ST_WAIT_HMAC:
        s_hmac[s_sub_idx++] = byte;
        if (s_sub_idx == HMAC_SIZE)
            s_state = ST_WAIT_CRC_H;
        break;

    case ST_WAIT_CRC_H:
        s_crc_h = byte;
        if (s_frame_idx > 0U) s_frame_idx--;
        s_state = ST_WAIT_CRC_L;
        break;

    case ST_WAIT_CRC_L: {
        uint8_t  crc_l    = byte;
        if (s_frame_idx > 0U) s_frame_idx--;
        uint16_t crc_calc = crc16(s_frame, s_frame_idx);
        uint16_t crc_recv = ((uint16_t)s_crc_h << 8) | crc_l;
        if (crc_calc != crc_recv) {
            reset_fsm();
        } else {
            s_state = ST_WAIT_EOF;
        }
        break;
    }

    case ST_WAIT_EOF:
        if (byte == 0x55U) process_cmd();
        reset_fsm();
        break;

    default:
        reset_fsm();
        break;
    }
}

///* F103
// * uart_cmd_rx.c — Réception WL5MOC → F103 (sans chiffrement)
// *
// * Flux : WL5MOC USART1 TX → F103 USART2 RX (PA3)
// *
// * Format trame :
// *   [0xAA][TYPE][LEN][DATA (LEN octets)][CRC16_H][CRC16_L][0x55]
// *
// * TYPE 0x07 = RTCM binaire  → ZED-F9P via UART4
// * TYPE 0x10 = Commande texte → ESP32 via USART3
// *
// * CRC16/CCITT-FALSE sur : SOF + TYPE + LEN + DATA
// */
//#include "uart_cmd_rx.h"
//#include "esp32_comm.h"
//#include "main.h"
//#include <string.h>
//
//extern UART_HandleTypeDef huart4;
//
//#define SEC_CMD_TEXT     0x10U
//#define SEC_MSG_RTCM_DL  0x07U
//#define MAX_DATA_LEN     192U
//
///* ── Machine à états ─────────────────────────────────────── */
//typedef enum {
//    ST_WAIT_SOF = 0,
//    ST_WAIT_TYPE,
//    ST_WAIT_LEN,
//    ST_WAIT_DATA,
//    ST_WAIT_CRC_H,
//    ST_WAIT_CRC_L,
//    ST_WAIT_EOF
//} CmdRxState_t;
//
///* ── Contexte ────────────────────────────────────────────── */
//uint8_t             s_cmd_rx_byte = 0U;
//static CmdRxState_t s_state     = ST_WAIT_SOF;
//static uint8_t      s_type      = 0U;
//static uint8_t      s_data_len  = 0U;
//static uint8_t      s_crc_h     = 0U;
//static uint8_t      s_sub_idx   = 0U;
//
///* s_frame = SOF(1) + TYPE(1) + LEN(1) + DATA(N) — utilisé pour CRC et dispatch */
//static uint8_t      s_frame[3U + MAX_DATA_LEN];
//static uint16_t     s_frame_idx = 0U;
//
//static CmdRxStats_t s_stats = {0};
//
///* ── CRC16/CCITT-FALSE ───────────────────────────────────── */
//static uint16_t crc16(const uint8_t *data, uint16_t len)
//{
//    uint16_t crc = 0xFFFFU;
//    for (uint16_t i = 0U; i < len; i++) {
//        crc ^= (uint16_t)data[i] << 8;
//        for (int j = 0; j < 8; j++)
//            crc = (crc & 0x8000U) ? (crc << 1) ^ 0x1021U : (crc << 1);
//    }
//    return crc;
//}
//
///* ── Dispatch trame validée ──────────────────────────────── */
//static void process_frame(void)
//{
//    /* données en clair à s_frame[3], longueur s_data_len */
//    const uint8_t *data = s_frame + 3U;
//
//    s_stats.frames_ok++;
//
//    if (s_type == SEC_MSG_RTCM_DL) {
//        HAL_UART_Transmit(&huart4, (uint8_t *)data, s_data_len, 500U);
//        s_stats.rtcm_ok++;
//        s_stats.rtcm_bytes_fwd += s_data_len;
//
//    } else if (s_type == SEC_CMD_TEXT) {
//        ESP32_Send((const char *)data, s_data_len);
//        s_stats.cmd_ok++;
//    }
//}
//
///* ── Reset FSM ───────────────────────────────────────────── */
//static void reset_fsm(void)
//{
//    s_state     = ST_WAIT_SOF;
//    s_sub_idx   = 0U;
//    s_frame_idx = 0U;
//    s_data_len  = 0U;
//}
//
///* ── API publique ────────────────────────────────────────── */
//
//void CmdRx_Init(void)
//{
//    reset_fsm();
//    memset(&s_stats, 0, sizeof(s_stats));
//}
//
//void CmdRx_Start(void)
//{
//    HAL_UART_Receive_IT(&huart2, &s_cmd_rx_byte, 1U);
//}
//
//const CmdRxStats_t *CmdRx_GetStats(void)
//{
//    return &s_stats;
//}
//
//void CmdRx_Feed(uint8_t byte)
//{
//    s_stats.bytes_raw++;
//
//    /* Capturer les 16 premiers octets bruts pour diagnostic de format */
//    if (s_stats.raw_cap_len < 16U)
//        s_stats.raw_cap[s_stats.raw_cap_len++] = byte;
//
//    /* Stocker dans frame buffer pour tout état sauf ST_WAIT_SOF */
//    if (s_state != ST_WAIT_SOF) {
//        if (s_frame_idx < (uint16_t)sizeof(s_frame))
//            s_frame[s_frame_idx++] = byte;
//    }
//
//    switch (s_state) {
//
//    case ST_WAIT_SOF:
//        if (byte == 0xAAU) {
//            reset_fsm();
//            s_frame[s_frame_idx++] = byte;  /* SOF stocké ici */
//            s_state = ST_WAIT_TYPE;
//        }
//        break;
//
//    case ST_WAIT_TYPE:
//        s_type = byte;
//        if (s_type != SEC_CMD_TEXT && s_type != SEC_MSG_RTCM_DL) {
//            s_stats.err_type++;
//            reset_fsm();
//        } else {
//            s_state = ST_WAIT_LEN;
//        }
//        break;
//
//    case ST_WAIT_LEN:
//        s_data_len = byte;
//        if (s_data_len == 0U || s_data_len > MAX_DATA_LEN) {
//            s_stats.err_len++;
//            reset_fsm();
//        } else {
//            s_sub_idx = 0U;
//            s_state   = ST_WAIT_DATA;
//        }
//        break;
//
//    case ST_WAIT_DATA:
//        /* byte déjà stocké en s_frame[3 + s_sub_idx] par le code du haut */
//        s_sub_idx++;
//        if (s_sub_idx == s_data_len) {
//            s_state = ST_WAIT_CRC_H;
//        }
//        break;
//
//    case ST_WAIT_CRC_H:
//        s_crc_h = byte;
//        if (s_frame_idx > 0U) s_frame_idx--;   /* exclure CRC_H du calcul */
//        s_state = ST_WAIT_CRC_L;
//        break;
//
//    case ST_WAIT_CRC_L: {
//        uint8_t  crc_l    = byte;
//        if (s_frame_idx > 0U) s_frame_idx--;   /* exclure CRC_L du calcul */
//        uint16_t crc_calc = crc16(s_frame, s_frame_idx);
//        uint16_t crc_recv = ((uint16_t)s_crc_h << 8) | crc_l;
//        if (crc_calc != crc_recv) {
//            s_stats.err_crc++;
//            s_stats.last_crc_calc = crc_calc;
//            s_stats.last_crc_recv = crc_recv;
//            s_stats.last_enc_len  = s_data_len;
//            reset_fsm();
//        } else {
//            s_state = ST_WAIT_EOF;
//        }
//        break;
//    }
//
//    case ST_WAIT_EOF:
//        if (byte == 0x55U) process_frame();
//        reset_fsm();
//        break;
//
//    default:
//        reset_fsm();
//        break;
//    }
//}
