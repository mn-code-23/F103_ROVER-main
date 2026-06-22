/* app_secure_output.c — Pont App_DebugTx → UART sécurisé (F103)
 *
 * Appelé depuis App_DebugTx() dans main.c après avoir modifié
 * APP_ENABLE_USART2_OUTPUT à 0 dans app_config.h.
 */
#include "app_secure_output.h"
#include "uart_secure_send.h"
#include <string.h>

/* ── Compteur de lignes envoyées (debug interne) ─────────── */
static uint32_t s_sent_count = 0UL;

/* ── Mapping préfixe → type ──────────────────────────────── */
typedef struct {
    const char *prefix;
    uint8_t     type;
} PrefixMap_t;

static const PrefixMap_t s_map[] = {
    { "#METEO;",    SEC_MSG_METEO },  /* 0x01 */
    { "#IMU;",      SEC_MSG_IMU   },  /* 0x02 */
    { "#GPS;",      SEC_MSG_GPS   },  /* 0x03 */
    { "#V21;",      SEC_MSG_V21   },  /* 0x04 */
    { "#TC;",       SEC_MSG_TC    },  /* 0x06 */
};
#define MAP_SIZE  (sizeof(s_map) / sizeof(s_map[0]))

/* ── API publique ────────────────────────────────────────── */

void AppSecureOutput_Init(void)
{
    s_sent_count = 0UL;
}

void AppSecureOutput_Send(const char *line)
{
    if (line == NULL || line[0] != '#') return;

    /* Chercher un préfixe connu */
    for (uint8_t i = 0U; i < (uint8_t)MAP_SIZE; i++) {
        size_t plen = strlen(s_map[i].prefix);
        if (strncmp(line, s_map[i].prefix, plen) == 0) {
            uint16_t len = (uint16_t)strlen(line);
            UART_SecureSend(s_map[i].type, line, len);
            s_sent_count++;
            return;
        }
    }
    /* Lignes ignorées : #GPS_WAIT, #IMU_WAIT, #RTCM, etc. */
}
