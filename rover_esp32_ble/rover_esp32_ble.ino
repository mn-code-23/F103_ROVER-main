/*
 * rover_esp32_ble.ino
 * Communication unidirectionnelle F103 → ESP32 → Tablette (BLE)
 *
 * Format d'entrée F103 (USART3, PD8) : ASCII "#TYPE;key=val;...\r\n" @ 115200 8N1
 * Format de sortie BLE : CSV NOTIFY sur caractéristiques GATT
 * UART : RX2=GPIO16, TX2=GPIO17
 *
 * Colonnes BLE envoyées à la tablette :
 *   IMU    : IMU,gite_deg,azimuth_deg,elevation_deg
 *   GPS    : GPS,lat,lon,alt_m,fix,sats
 *   METEO  : METEO,temp_air_C,humidity_%,pressure_hPa,temp_poudre_C
 *   VECTOR : VECTOR,azimuth_deg,elevation_deg,distance_m,gisement_deg,denivelee_m
 */

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <nvs_flash.h>
#include <esp_random.h>

/* ── UUIDs ─────────────────────────────────────────────────── */
#define SVC_UUID         "ROVER000-0001-0001-0001-000000000001"
#define CHAR_METEO_UUID  "ROVER000-0001-0001-0001-000000000002"
#define CHAR_GPS_UUID    "ROVER000-0001-0001-0001-000000000003"
#define CHAR_IMU_UUID    "ROVER000-0001-0001-0001-000000000004"
#define CHAR_VECTOR_UUID "ROVER000-0001-0001-0001-000000000005"
#define CHAR_CMD_UUID    "ROVER000-0001-0001-0001-000000000006"

/* ── UART RX ────────────────────────────────────────────────── */
#define LINE_BUF_SIZE 256

/* ── Variables globales ─────────────────────────────────────── */
BLECharacteristic *cMeteo  = nullptr;
BLECharacteristic *cGPS    = nullptr;
BLECharacteristic *cIMU    = nullptr;
BLECharacteristic *cVector = nullptr;
BLECharacteristic *cCMD    = nullptr;
BLEServer         *pServer = nullptr;
bool               connected = false;

static char lineBuf[LINE_BUF_SIZE];
static int  lineLen = 0;

/* Cache température poudre (reçue par #TC, fusionnée dans METEO) */
static float s_poudre_c = 0.0f;

/* ── Callbacks BLE ──────────────────────────────────────────── */
class ServerCB : public BLEServerCallbacks {
    void onConnect(BLEServer *s, esp_ble_gatts_cb_param_t *p) override {
        uint8_t *mac = p->connect.remote_bda;
        Serial.printf("[BLE] Connexion en cours %02X:%02X:%02X:%02X:%02X:%02X\n",
                      mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);
    }
    void onDisconnect(BLEServer *s) override {
        connected = false;
        Serial.println("[BLE] Deconnecte → relance advertising...");
        BLEDevice::startAdvertising();
    }
};

class MySecurityCB : public BLESecurityCallbacks {
public:
    uint32_t onPassKeyRequest() override { return 0; }

    void onPassKeyNotify(uint32_t pass_key) override {
        Serial.println("==============================");
        Serial.printf("  CODE APPAIRAGE : %06u\n", pass_key);
        Serial.println("==============================");
        Serial.println("[BLE] Saisir ce code sur la tablette");
    }

    bool onConfirmPIN(uint32_t pin) override {
        Serial.printf("[BLE] Confirmation PIN : %06u OK\n", pin);
        return true;
    }

    bool onSecurityRequest() override {
        Serial.println("[BLE] Demande securite recue → acceptee");
        return true;
    }

    void onAuthenticationComplete(esp_ble_auth_cmpl_t auth_cmpl) override {
        if (auth_cmpl.success) {
            Serial.println("[BLE] Appairage reussi — donnees activees");
            connected = true;
        } else {
            Serial.printf("[BLE] Echec appairage, raison : %d\n", auth_cmpl.fail_reason);
            connected = false;
        }
    }
};

/* ─────────────────────────────────────────────────────────────
 * Helpers de parsing ASCII
 * ──────────────────────────────────────────────────────────── */

/* Retourne un pointeur vers la valeur de "key=" dans la ligne,
 * NULL si la clé n'existe pas. */
static const char *getField(const char *line, const char *key) {
    const char *p = strstr(line, key);
    if (!p) return nullptr;
    p += strlen(key);
    if (*p != '=') return nullptr;
    return p + 1;
}

/* Convertit "X,X" ou "X.X" en float (gère la virgule française). */
static float parseDecimal(const char *s) {
    if (!s) return 0.0f;
    char buf[24];
    uint8_t i = 0;
    while (*s && *s != ';' && *s != '\r' && *s != '\n' && i < 23) {
        buf[i++] = (*s == ',') ? '.' : *s;
        s++;
    }
    buf[i] = '\0';
    return (float)atof(buf);
}

/* Extrait un entier signé depuis la valeur d'un champ. */
static long parseLong(const char *s) {
    if (!s) return 0;
    return atol(s);
}

/* NOUVEAU: Extrait une chaîne de caractères (pour utm, mgrs...) */
static void parseString(const char *s, char *out, size_t max_len) {
    if (!s || !out || max_len == 0) {
        if (out && max_len > 0) out[0] = '\0';
        return;
    }
    size_t i = 0;
    while (*s && *s != ';' && *s != '\r' && *s != '\n' && i < max_len - 1) {
        out[i++] = *s++;
    }
    out[i] = '\0';
}

/* Notifie la tablette BLE avec une chaîne CSV. */
static void bleSend(BLECharacteristic *c, const char *csv) {
    if (!connected || !c) return;
    c->setValue((uint8_t*)csv, strlen(csv));
    c->notify();
    Serial.printf("[BLE→TAB] %s\n", csv);
}

/* ─────────────────────────────────────────────────────────────
 * Traitement d'une ligne ASCII complète reçue du F103
 *
 * Formats attendus :
 *   #IMU;gite=X,X;azimuth=X,X;elevation=X,X
 *   #GPS;fix=X;sats=X;lat=Xe7;lon=Xe7;utm=...;mgrs=...;alt_cm=X
 *   #GPS;fix=X;sats=X;valid=0;...          ← ignoré (pas de fix)
 *   #METEO;ambiante=X,X;humidite=X;pression_hpa=X;alt_cm=X
 *   #V21;distance_m=X.XXX;azimuth=X.XXX;elevation=X.XXX;...
 *   #TC;thermocouple=X,X;interne=X,X;...   ← mis en cache pour METEO
 *   #GPS_WAIT/... #IMU_WAIT/... #*_START   ← ignorés
 * ──────────────────────────────────────────────────────────── */
static void processLine(const char *line) {

    /* ── IMU ─────────────────────────────────────────────────
     * #IMU;gite=X,X;azimuth=X,X;elevation=X,X
     * Sortie BLE : IMU,gite_deg,azimuth_deg,elevation_deg
     * ──────────────────────────────────────────────────────── */
    if (strncmp(line, "#IMU;", 5) == 0) {
        float gite      = parseDecimal(getField(line, "gite"));
        float azimuth   = parseDecimal(getField(line, "azimuth"));
        float elevation = parseDecimal(getField(line, "elevation"));

        char csv[64];
        snprintf(csv, sizeof(csv), "IMU,%.1f,%.1f,%.1f",
                 gite, azimuth, elevation);
        bleSend(cIMU, csv);
        return;
    }

    /* ── GPS ─────────────────────────────────────────────────
     * #GPS;fix=X;sats=X;lat=Xe7;lon=Xe7;utm=...;mgrs=...;alt_cm=X
     * Sortie BLE : GPS,lat,lon,alt_m,fix,sats
     * Les lignes valid=0 (pas de fix) sont ignorées.
     * ──────────────────────────────────────────────────────── */
    if (strncmp(line, "#GPS;", 5) == 0) {
        const char *fv = getField(line, "valid");
        if (fv && *fv == '0') return;   /* pas de fix → inutile */

        long lat_e7 = parseLong(getField(line, "lat"));
        long lon_e7 = parseLong(getField(line, "lon"));
        long alt_cm = parseLong(getField(line, "alt_cm"));
        long fix    = parseLong(getField(line, "fix"));
        long sats   = parseLong(getField(line, "sats"));

        char csv[80];
        snprintf(csv, sizeof(csv), "GPS,%.7f,%.7f,%.1f,%ld,%ld",
                 lat_e7 / 1e7, lon_e7 / 1e7, alt_cm / 100.0f,
                 fix, sats);
        bleSend(cGPS, csv);
        return;
    }

    /* ── METEO ───────────────────────────────────────────────
     * #METEO;ambiante=X,X;humidite=X;pression_hpa=X;alt_cm=X
     * Sortie BLE : METEO,temp_air_C,humidity_%,pressure_hPa,temp_poudre_C
     * La température poudre vient du dernier #TC reçu.
     * ──────────────────────────────────────────────────────── */
    if (strncmp(line, "#METEO;", 7) == 0) {
        float temp_c   = parseDecimal(getField(line, "ambiante"));
        long  humidity = parseLong(getField(line, "humidite"));
        long  pression = parseLong(getField(line, "pression_hpa"));

        char csv[80];
        snprintf(csv, sizeof(csv), "METEO,%.1f,%ld,%ld,%.1f",
                 temp_c, humidity, pression, s_poudre_c);
        bleSend(cMeteo, csv);
        return;
    }

    /* ── VECTOR21 ────────────────────────────────────────────
     * #V21;distance_m=X.XXX;azimuth=X.XXX;elevation=X.XXX;
     *      horizontal=X;calc=X;denivelee=X.XXX;gisement=X.XXX;...
     * Sortie BLE : VECTOR,azimuth_deg,elevation_deg,distance_m,
     *                      gisement_deg,denivelee_m
     * ──────────────────────────────────────────────────────── */
    if (strncmp(line, "#V21;", 5) == 0) {
        float dist    = parseDecimal(getField(line, "distance_m"));
        float azimuth = parseDecimal(getField(line, "azimuth"));
        float elev    = parseDecimal(getField(line, "elevation"));
        float gismt   = parseDecimal(getField(line, "gisement"));
        float deniv   = parseDecimal(getField(line, "denivelee"));

        char csv[96];
        snprintf(csv, sizeof(csv), "VECTOR,%.3f,%.3f,%.3f,%.3f,%.3f",
                 azimuth, elev, dist, gismt, deniv);
        bleSend(cVector, csv);
        return;
    }

    /* ── TC (thermocouple poudre) — mis en cache ─────────────
     * #TC;thermocouple=X,X;interne=X,X;fault=X;raw=0x...
     * Pas de notify BLE direct : fusionné dans le prochain METEO.
     * ──────────────────────────────────────────────────────── */
    if (strncmp(line, "#TC;", 4) == 0) {
        const char *f = getField(line, "thermocouple");
        if (f && strncmp(f, "ERR", 3) != 0)
            s_poudre_c = parseDecimal(f);
        return;
    }

    /* Toutes les autres lignes (#GPS_WAIT, #IMU_WAIT, #*_START) sont ignorées */
}

/* ─────────────────────────────────────────────────────────────
 * Réception UART non-bloquante — accumulation ligne par ligne
 * ──────────────────────────────────────────────────────────── */
static void readUART() {
    while (Serial2.available()) {
        char c = (char)Serial2.read();

        if (c == '\n') {
            lineBuf[lineLen] = '\0';
            if (lineLen > 0 && lineBuf[0] == '#')
                processLine(lineBuf);
            lineLen = 0;
            continue;
        }

        if (c == '\r') continue;    /* ignorer CR */

        if (lineLen < LINE_BUF_SIZE - 1)
            lineBuf[lineLen++] = c;
        else
            lineLen = 0;            /* overflow → reset */
    }
}

/* ── Initialisation BLE ─────────────────────────────────────── */
static void initBLE() {
    BLEDevice::init("ROVER-01");

    BLEDevice::setEncryptionLevel(ESP_BLE_SEC_ENCRYPT_MITM);
    BLEDevice::setSecurityCallbacks(new MySecurityCB());

    BLESecurity *sec = new BLESecurity();
    sec->setAuthenticationMode(ESP_LE_AUTH_REQ_SC_MITM_BOND);
    sec->setCapability(ESP_IO_CAP_OUT);
    sec->setInitEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
    sec->setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
    sec->setKeySize(16);

    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new ServerCB());
    BLEService *svc = pServer->createService(SVC_UUID);

    auto makeNotify = [&](const char *uuid) -> BLECharacteristic* {
        BLECharacteristic *c = svc->createCharacteristic(
            uuid,
            BLECharacteristic::PROPERTY_NOTIFY |
            BLECharacteristic::PROPERTY_READ);
        c->addDescriptor(new BLE2902());
        return c;
    };

    cMeteo  = makeNotify(CHAR_METEO_UUID);
    cGPS    = makeNotify(CHAR_GPS_UUID);
    cIMU    = makeNotify(CHAR_IMU_UUID);
    cVector = makeNotify(CHAR_VECTOR_UUID);
    cCMD    = makeNotify(CHAR_CMD_UUID);

    svc->start();

    BLEAdvertising *adv = BLEDevice::getAdvertising();
    adv->addServiceUUID(SVC_UUID);
    adv->setScanResponse(true);
    BLEDevice::startAdvertising();

    Serial.println("[BLE] Pret — nom: ROVER-01");
    Serial.println("[BLE] En attente de la tablette...");
}

/* ── Setup & Loop ───────────────────────────────────────────── */
void setup() {
    Serial.begin(115200);

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* USART3 F103 PD8(TX)→GPIO16(RX), PD9(RX)←GPIO17(TX) */
    Serial2.begin(115200, SERIAL_8N1, 16, 17);
    initBLE();
    Serial.println("[ROVER-ESP32] Demarre");
}

void loop() {
    readUART();
    delay(1);
}
