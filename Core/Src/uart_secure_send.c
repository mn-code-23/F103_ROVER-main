/* uart_secure_send.c — Émission sécurisée UART (F103 Nouveau)
 * Bibliothèque crypto : B-Con (aes.h/sha256.h)
 * USART2 → WL5MOC USART1 (PA2 TX)
 *
 * Format trame :
 * [AA][TYPE][SEQ 4B][ENC_LEN][PAYLOAD AES-CTR][HMAC 8B][CRC16 2B][55]
 */
#include "uart_secure_send.h"
#include "uart_security_keys.h"
#include "aes.h"
#include "sha256_sw.h"
#include "main.h"
#include <string.h>

/* ── Compteurs anti-rejeu par type (0x01..0x10) ─────────── */
static uint32_t s_seq[17] = {0};  /* index = type, 0 non utilisé */

/* ── CRC16/CCITT-FALSE ───────────────────────────────────── */
static uint16_t crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++)
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
    return crc;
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

///* ── AES-128-CTR avec B-Con (aes_key_setup / aes_encrypt) ── */
//static void aes128_ctr(const uint8_t *key,
//                       const uint8_t *iv,
//                       const uint8_t *input,
//                       uint8_t       *output,
//                       uint32_t       length)
//{
//    WORD    key_sched[60];
//    uint8_t ctr[16], ks[16];
//    uint32_t counter = 0;
//
//    aes_key_setup(key, key_sched, 128);
//    memcpy(ctr, iv, 16);
//
//    for (uint32_t i = 0; i < length; i++) {
//        if (i % 16 == 0) {
//            ctr[12] = (uint8_t)(counter >> 24);
//            ctr[13] = (uint8_t)(counter >> 16);
//            ctr[14] = (uint8_t)(counter >>  8);
//            ctr[15] = (uint8_t)(counter);
//            aes_encrypt(ctr, ks, key_sched, 128);
//            counter++;
//        }
//        output[i] = input[i] ^ ks[i % 16];
//    }
//}

/* ── HMAC-SHA256 tronqué 8 octets ───────────────────────── */
static void hmac_sha256_8(const uint8_t *key,  uint32_t key_len,
                           const uint8_t *data, uint32_t data_len,
                           uint8_t        out[8])
{
    uint8_t    k_ipad[64], k_opad[64];
    uint8_t    inner[32],  outer[32];
    SHA256_CTX ctx;

    memset(k_ipad, 0x36, 64);
    memset(k_opad, 0x5c, 64);
    for (uint32_t i = 0; i < key_len && i < 64; i++) {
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

/* ── Fonction interne d'envoi ────────────────────────────── */
static void _send(uint8_t type, const uint8_t *plain_in, uint16_t plain_len)
{
    if (type < 1 || type > 0x10) return;
    if (plain_len == 0 || plain_len > 190) return;

    /* Copie + padding AES à multiple de 16 */
    uint8_t plain[200];
    memcpy(plain, plain_in, plain_len);
    uint8_t padded_len = (uint8_t)(((plain_len + 15) / 16) * 16);
    memset(plain + plain_len, 0, padded_len - plain_len);

    /* Incrémenter compteur anti-rejeu */
    uint32_t seq = ++s_seq[type];

    /* IV = type(1) + seq(4) + 0x00...(11) */
    uint8_t iv[16] = {0};
    iv[0] = type;
    iv[1] = (uint8_t)(seq >> 24);
    iv[2] = (uint8_t)(seq >> 16);
    iv[3] = (uint8_t)(seq >>  8);
    iv[4] = (uint8_t)(seq);

    /* Chiffrement AES-128-CTR */
    uint8_t cipher[200];
    aes128_ctr(UART_AES_KEY, iv, plain, cipher, padded_len);

    /* Buffer authentifié : type(1)+seq(4)+enc_len(1)+cipher(N) */
    uint8_t auth[206];
    uint8_t auth_len = 0;
    auth[auth_len++] = type;
    auth[auth_len++] = (uint8_t)(seq >> 24);
    auth[auth_len++] = (uint8_t)(seq >> 16);
    auth[auth_len++] = (uint8_t)(seq >>  8);
    auth[auth_len++] = (uint8_t)(seq);
    auth[auth_len++] = padded_len;
    memcpy(auth + auth_len, cipher, padded_len);
    auth_len = (uint8_t)(auth_len + padded_len);

    /* HMAC-SHA256 tronqué 8 octets */
    uint8_t hmac[8];
    hmac_sha256_8(UART_HMAC_KEY, 16, auth, auth_len, hmac);

    /* Construction trame finale */
    uint8_t frame[220];
    uint8_t idx = 0;

    frame[idx++] = 0xAAU;               /* SOF         */
    frame[idx++] = type;                /* TYPE        */
    frame[idx++] = (uint8_t)(seq>>24);  /* SEQ [3]     */
    frame[idx++] = (uint8_t)(seq>>16);  /* SEQ [2]     */
    frame[idx++] = (uint8_t)(seq>> 8);  /* SEQ [1]     */
    frame[idx++] = (uint8_t)(seq);      /* SEQ [0]     */
    frame[idx++] = padded_len;          /* ENC_LEN     */
    memcpy(frame + idx, cipher, padded_len);
    idx = (uint8_t)(idx + padded_len);  /* PAYLOAD     */
    memcpy(frame + idx, hmac, 8);
    idx = (uint8_t)(idx + 8);           /* HMAC        */

    uint16_t crc = crc16(frame, idx);
    frame[idx++] = (uint8_t)(crc >> 8); /* CRC hi      */
    frame[idx++] = (uint8_t)(crc);      /* CRC lo      */
    frame[idx++] = 0x55U;               /* EOF         */

    HAL_UART_Transmit(&huart2, frame, idx, 500U);
}

/* ── API publique ────────────────────────────────────────── */

void UART_SecureSend(uint8_t type, const char *ascii, uint16_t len)
{
    if (len == 0U && ascii != NULL)
        len = (uint16_t)strlen(ascii);
    _send(type, (const uint8_t *)ascii, len);
}

void UART_SecureSendBin(uint8_t type, const uint8_t *data, uint16_t len)
{
    _send(type, data, len);
}
