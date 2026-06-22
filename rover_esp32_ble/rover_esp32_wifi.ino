/*
 * rover_esp32_wifi_v4.ino
 * Communication unidirectionnelle F103 → ESP32 → Tablette (WiFi / WebSocket)
 *
 * Basé sur la spécification fournie : AP autonome, page HTTP de diagnostic,
 * WebSocket sur le port 81 avec keepalive, parsing stable et envoi temps réel.
 * Bibliothèque requise : arduinoWebSockets (Links2004)
 */

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>

/* CONFIGURATION */
#define WIFI_SSID        "ROVER-01"
#define WIFI_PASSWORD    "ROVER_PASS"
#define AP_CHANNEL       6
#define AP_MAX_CONN      4

#define WS_PORT          81
#define HTTP_PORT        80

#define UART_RX_PIN      16
#define UART_TX_PIN      17
#define UART_BAUD        115200

#define UART_TIMEOUT_MS  5000
#define LINE_BUF_SIZE    300

/* Keepalive ping interval */
#define WS_PING_INTERVAL_MS 20000UL

/* SERVERS */
WebServer        httpServer(HTTP_PORT);
WebSocketsServer wsServer(WS_PORT);

/* STATE */
static bool      wsAnyClient     = false;
static uint32_t  lastPingMs      = 0;
static uint32_t  s_msgSent       = 0;
static uint32_t  s_msgDropped    = 0;

/* UART buffer */
static char      lineBuf[LINE_BUF_SIZE];
static int       lineLen         = 0;
static uint32_t  lastUartMs      = 0;
static bool      uartTimeoutSent = false;

/* Last values for diagnostic page */
static char s_lastIMU[80]  = "—";
static char s_lastGPS[160] = "—";
static char s_lastTC[32]   = "—";
static char s_lastCMD[128] = "—";

/* HTML diagnostic page (embedded) */
static const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="fr">
<head>
  <meta charset="UTF-8">
  <title>ROVER-01 Diagnostic</title>
  <style>body{font-family:monospace;background:#0d0d0d;color:#ccc;padding:1.2em}
  .row{display:flex;margin:.3em 0}.lbl{width:9em;color:#607d8b}.val{color:#ffd54f}
  .ok{color:#66bb6a}.err{color:#ef5350}.cmd{color:#ce93d8}.dot{display:inline-block;width:9px;height:9px;border-radius:50%;margin-right:6px;background:#ef5350}
  .dot.on{background:#66bb6a}</style>
</head>
<body>
  <h1>&#128752; ROVER-01 &mdash; Diagnostic WiFi</h1>
  <div class="row"><span class="lbl">WebSocket</span><span><span class="dot" id="dot"></span><span id="st" class="err">Connexion...</span></span></div>
  <hr>
  <div class="row"><span class="lbl">IMU</span>  <span id="imu" class="val">—</span></div>
  <div class="row"><span class="lbl">GPS</span>  <span id="gps" class="val">—</span></div>
  <div class="row"><span class="lbl">TC</span>   <span id="tc"  class="val">—</span></div>
  <div class="row"><span class="lbl">CMD</span>  <span id="cmd" class="cmd">—</span></div>
  <hr>
  <div class="row"><span class="lbl">Reçus</span>   <span id="cnt" class="val">0</span></div>
  <script>
    var ws, cnt=0, reconnTimer=null;
    function connect(){
      ws = new WebSocket('ws://' + location.hostname + ':81/');
      ws.onopen = function(){ clearTimeout(reconnTimer); document.getElementById('dot').className='dot on'; document.getElementById('st').className='ok'; document.getElementById('st').textContent='CONNECTÉ'; };
      ws.onclose = function(){ document.getElementById('dot').className='dot'; document.getElementById('st').className='err'; document.getElementById('st').textContent='Reconnexion dans 2 s...'; reconnTimer=setTimeout(connect,2000); };
      ws.onerror = function(){ ws.close(); };
      ws.onmessage = function(e){ var d=e.data; cnt++; document.getElementById('cnt').textContent=cnt; if(d.startsWith('IMU')) document.getElementById('imu').textContent=d; else if(d.startsWith('GPS')) document.getElementById('gps').textContent=d; else if(d.startsWith('TC,')) document.getElementById('tc').textContent=d; else if(d.startsWith('CMD')) document.getElementById('cmd').textContent=d; };
    }
    connect();
  </script>
</body>
</html>
)rawliteral";

/* Helper: send frame via WebSocket (broadcast) */
static void wsSend(const char *frame) {
    if (wsServer.connectedClients() == 0) { s_msgDropped++; return; }
    wsServer.broadcastTXT(frame);
    s_msgSent++;
    /* Log moins verbeux pour éviter de bloquer l'envoi en cas de fort débit. */
    if ((s_msgSent & 0x3F) == 0) { /* tous les 64 envois */
        Serial.printf("[WS] sent=%lu dropped=%lu\n", (unsigned long)s_msgSent, (unsigned long)s_msgDropped);
    }
}

/* Send command frame even if no client (log & keep last CMD) */
static void wsSendCmd(const char *code) {
    char buf[128];
    snprintf(buf, sizeof(buf), "CMD,%s", code);
    if (wsAnyClient) wsServer.broadcastTXT(buf);
    strncpy(s_lastCMD, buf, sizeof(s_lastCMD)-1); s_lastCMD[sizeof(s_lastCMD)-1]='\0';
    Serial.printf("[CMD→TAB] %s\n", buf);
}

/* Keepalive ping */
static void wsPingAll() {
    if (!wsAnyClient) return;
    wsServer.broadcastPing();
}

/* WebSocket callbacks */
static void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
    switch (type) {
        case WStype_CONNECTED: {
            IPAddress ip = wsServer.remoteIP(num);
            Serial.printf("[WS] Client #%u connecté depuis %s\n", num, ip.toString().c_str());
            wsAnyClient = true;
            lastPingMs = millis();
            wsServer.sendTXT(num, "CMD,READY");
            strncpy(s_lastCMD, "CMD,READY", sizeof(s_lastCMD)-1);
            break;
        }
        case WStype_DISCONNECTED:
            Serial.printf("[WS] Client #%u déconnecté\n", num);
            wsAnyClient = (wsServer.connectedClients() > 0);
            break;
        case WStype_PONG:
            /* actualise le timer de keepalive à la réception d'un pong */
            lastPingMs = millis();
            /* log très léger */
            Serial.printf("[WS] Pong #%u\n", num);
            break;
        case WStype_TEXT:
            Serial.printf("[WS←TAB] #%u : %s\n", num, (char*)payload);
            break;
        default:
            break;
    }
}

/* Parsing helpers */
static const char *getField(const char *line, const char *key) {
    const char *p = strstr(line, key);
    if (!p) return nullptr;
    p += strlen(key);
    if (*p != '=') return nullptr;
    return p + 1;
}

static void copyField(const char *src, char *dst, size_t maxLen) {
    if (!src || !dst || maxLen == 0) { if (dst) dst[0] = '\0'; return; }
    size_t i=0;
    while (*src && *src != ';' && *src != '\r' && *src != '\n' && i < maxLen-1) dst[i++] = *src++;
    dst[i] = '\0';
}

static float parseDecimal(const char *s) {
    if (!s) return 0.0f;
    char buf[24]; uint8_t i=0;
    while (*s && *s != ';' && *s != '\r' && *s != '\n' && i<23) buf[i++] = (*s++ == ',') ? '.' : *(s-1);
    buf[i] = '\0';
    return (float)atof(buf);
}

static long parseLong(const char *s) { return s ? atol(s) : 0L; }

/* Process F103 lines: IMU, TC, GPS, CMD */
static void processLine(const char *line) {
    if (strncmp(line, "#IMU;", 5) == 0) {
        float gite = parseDecimal(getField(line, "gite"));
        float az = parseDecimal(getField(line, "azimuth"));
        float el = parseDecimal(getField(line, "elevation"));
        char dir[16] = "?"; copyField(getField(line, "direction"), dir, sizeof(dir));
        char csv[96]; snprintf(csv, sizeof(csv), "IMU,%.1f,%.1f,%s,%.1f", gite, az, dir, el);
        strncpy(s_lastIMU, csv, sizeof(s_lastIMU)-1); s_lastIMU[sizeof(s_lastIMU)-1]='\0';
        wsSend(csv); return;
    }
    if (strncmp(line, "#TC;", 4) == 0) {
        const char *f = getField(line, "thermocouple");
        if (!f || strncmp(f, "ERR", 3) == 0) { wsSendCmd("TC_ERROR"); return; }
        char csv[32]; snprintf(csv, sizeof(csv), "TC,%.1f", parseDecimal(f));
        strncpy(s_lastTC, csv, sizeof(s_lastTC)-1); s_lastTC[sizeof(s_lastTC)-1]='\0';
        wsSend(csv); return;
    }
    if (strncmp(line, "#GPS;", 5) == 0) {
        const char *fv = getField(line, "valid"); if (fv && *fv == '0') { wsSendCmd("GPS_LOST"); return; }
        long lat_e7 = parseLong(getField(line, "lat")); long lon_e7 = parseLong(getField(line, "lon"));
        long alt_cm = parseLong(getField(line, "alt_cm")); long fix = parseLong(getField(line, "fix")); long sats = parseLong(getField(line, "sats"));
        char utm[48] = ""; char mgrs[48] = ""; copyField(getField(line, "utm"), utm, sizeof(utm)); copyField(getField(line, "mgrs"), mgrs, sizeof(mgrs));
        char csv[220]; snprintf(csv, sizeof(csv), "GPS,%.7f,%.7f,%.1f,%ld,%ld,%s,%s", lat_e7/1e7, lon_e7/1e7, alt_cm/100.0f, fix, sats, utm, mgrs);
        strncpy(s_lastGPS, csv, sizeof(s_lastGPS)-1); s_lastGPS[sizeof(s_lastGPS)-1]='\0'; wsSend(csv); return;
    }
    if (strncmp(line, "#CMD;", 5) == 0) {
        const char *payload = line + 5; if (*payload == '\0') return; char frame[180]; snprintf(frame, sizeof(frame), "CMD,%s", payload);
        strncpy(s_lastCMD, frame, sizeof(s_lastCMD)-1); s_lastCMD[sizeof(s_lastCMD)-1]='\0'; wsSend(frame); return;
    }
}

/* UART receive non-blocking + timeout watchdog */
static void readUART() {
    while (Serial2.available()) {
        char c = (char)Serial2.read();
        lastUartMs = millis(); uartTimeoutSent = false;
        if (c == '\n') { lineBuf[lineLen] = '\0'; if (lineLen>0 && lineBuf[0]=='#') processLine(lineBuf); lineLen = 0; continue; }
        if (c == '\r') continue; if (lineLen < LINE_BUF_SIZE-1) lineBuf[lineLen++] = c; else lineLen = 0;
    }
    if (!uartTimeoutSent && lastUartMs>0 && (millis()-lastUartMs) > UART_TIMEOUT_MS) { wsSendCmd("UART_TIMEOUT"); uartTimeoutSent = true; }
}

/* WiFi AP init */
static void initWiFiAP() {
    WiFi.mode(WIFI_AP);
    IPAddress apIP(192,168,4,1);
    WiFi.softAPConfig(apIP, apIP, IPAddress(255,255,255,0));
    bool ok = WiFi.softAP(WIFI_SSID, WIFI_PASSWORD, AP_CHANNEL, 0, AP_MAX_CONN);
    if (ok) { Serial.printf("[WiFi] AP démarré — SSID : %s\n", WIFI_SSID); Serial.printf("[WiFi] IP : %s\n", WiFi.softAPIP().toString().c_str()); }
    else Serial.println("[WiFi] ERREUR : impossible de démarrer l'AP !");
}

/* HTTP + WS init */
static void initServers() {
    httpServer.on("/", HTTP_GET, [](){ httpServer.send_P(200, "text/html", HTML_PAGE); });
    httpServer.on("/status", HTTP_GET, [](){ char json[512]; snprintf(json, sizeof(json), "{\"clients\":%d,\"sent\":%lu,\"dropped\":%lu,\"imu\":\"%s\",\"gps\":\"%s\",\"tc\":\"%s\",\"cmd\":\"%s\"}", (int)wsServer.connectedClients(), (unsigned long)s_msgSent, (unsigned long)s_msgDropped, s_lastIMU, s_lastGPS, s_lastTC, s_lastCMD); httpServer.send(200, "application/json", json); });
    httpServer.onNotFound([](){ httpServer.send(404, "text/plain", "Not found"); });
    httpServer.begin(); Serial.printf("[HTTP] Port %d\n", HTTP_PORT);
    wsServer.begin(); wsServer.onEvent(onWebSocketEvent); Serial.printf("[WS] Port %d — ws://192.168.4.1:%d/\n", WS_PORT, WS_PORT);
}

void setup() {
    Serial.begin(115200); delay(200);
    Serial.println("\n╔══════════════════════════════╗");
    Serial.println("║   ROVER-ESP32-WIFI v4 démarrage ║");
    Serial.println("╚══════════════════════════════╝");
    Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    initWiFiAP(); initServers(); lastPingMs = millis();
    Serial.println("────────────────────────────────");
    Serial.printf("  SSID      : %s\n", WIFI_SSID);
    Serial.printf("  Password  : %s\n", WIFI_PASSWORD);
    Serial.printf("  WebSocket : ws://192.168.4.1:%d/\n", WS_PORT);
    Serial.printf("  Diagnostic: http://192.168.4.1/\n");
    Serial.printf("  Keepalive : ping toutes les %lu s\n", WS_PING_INTERVAL_MS/1000UL);
    Serial.println("────────────────────────────────");
    Serial.println("En attente de la tablette...");
}

void loop() {
    readUART(); wsServer.loop(); httpServer.handleClient();
    uint32_t now = millis(); if (wsAnyClient && (now - lastPingMs) >= WS_PING_INTERVAL_MS) { wsPingAll(); lastPingMs = now; }
    delay(1);
}
