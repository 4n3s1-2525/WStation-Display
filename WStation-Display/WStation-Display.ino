/**
 * @file WDisplay.ino
 * @brief Dashboard Meteo & Diagnostica MQTT per Waveshare ESP32-S3-RLCD-4.2
 * @details
 *  - Pinout ufficiale Waveshare ST7305: SCK=11, MOSI=12, DC=5, CS=40, RST=41, TE=6
 *  - Driver nativo U8g2 (>= v2.36.18): U8G2_ST7305_300X400_F_4W_HW_SPI (Landscape 400x300)
 *  - Orario NTP italiano automatico (CET/CEST) stampato solo alla ricezione dati (battery-friendly)
 *  - Doppio topic MQTT: dati meteo + diagnostica stazione ("wstation/error")
 *  - Validazione rigorosa JSON, filtro valori fuori scala e watchdog dati obsoleti
 */

#include <Arduino.h>
#include <WiFi.h>
#include <SPI.h>
#include <time.h>
#include <math.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <U8g2lib.h>

// ============================================================================
// 1. CONFIGURAZIONE UTENTE (WI-FI, MQTT, NTP, SOGLIE)
// ============================================================================
const char* WIFI_SSID          = "IL_TUO_WIFI_SSID";
const char* WIFI_PASS          = "LA_TUA_WIFI_PASSWORD";

const char* MQTT_SERVER        = "192.168.1.100";
const uint16_t MQTT_PORT       = 1883;
const char* MQTT_USER          = "mqtt_user";           // "" se non usato
const char* MQTT_PASS          = "mqtt_password";       // "" se non usato
const char* MQTT_CLIENTID      = "ESP32S3_RLCD_42";

// Topic MQTT
const char* MQTT_WEATHER_TOPIC = "wstation/data";
const char* MQTT_ERROR_TOPIC   = "wstation/error";

// Fuso orario Italia (CET-1CEST, cambio ora legale/solare automatico)
const char* NTP_TIMEZONE       = "CET-1CEST,M3.5.0/2,M10.5.0/3";
const char* NTP_SERVER_1       = "pool.ntp.org";
const char* NTP_SERVER_2       = "time.inrim.it";

// Se non arrivano pacchetti meteo per oltre 35 minuti (3 cicli da 10 min + margine), segnala dato obsoleto
const unsigned long STALE_DATA_TIMEOUT_MS = 35UL * 60UL * 1000UL;

// Intervalli non bloccanti di riconnessione
const unsigned long WIFI_RETRY_INTERVAL_MS = 10000UL;
const unsigned long MQTT_RETRY_INTERVAL_MS = 5000UL;

// ============================================================================
// 2. PINOUT UFFICIALE WAVESHARE ESP32-S3-RLCD-4.2
// ============================================================================
#define RLCD_SCK_PIN    11
#define RLCD_MOSI_PIN   12
#define RLCD_DC_PIN     5
#define RLCD_CS_PIN     40
#define RLCD_RST_PIN    41
#define RLCD_TE_PIN     6

#define SCREEN_WIDTH    400
#define SCREEN_HEIGHT   300

// ============================================================================
// 3. LIMITI FISICI DI VALIDAZIONE (SANITY CHECK ANTI-VALORI ERRATI)
// ============================================================================
#define MIN_TEMP_C      -45.0f
#define MAX_TEMP_C       65.0f
#define MIN_HUM_PCT       0.0f
#define MAX_HUM_PCT     100.0f
#define MIN_DEW_C       -60.0f
#define MAX_DEW_C        60.0f
#define MIN_PRESS_HPA   850.0f
#define MAX_PRESS_HPA  1100.0f
#define MIN_RAIN_MM       0.0f
#define MAX_RAIN_MM    1000.0f

// ============================================================================
// 4. STRUTTURE DATI APPLICATIVE E DIAGNOSTICHE
// ============================================================================
struct WeatherData {
  float temperature   = 0.0f;
  float humidity      = 0.0f;
  float dewpoint      = 0.0f;
  float pressure      = 0.0f;
  float watermm       = 0.0f;
  float watermmdaily  = 0.0f;

  // Validità individuale di ciascun parametro (per mostrare "--.-" solo sul sensore guasto)
  bool tempOk         = false;
  bool humOk          = false;
  bool dewOk          = false;
  bool pressOk        = false;
  bool rainOk         = false;
  bool rainDailyOk    = false;

  bool hasEverReceived          = false;
  bool lastPacketHadAnomaly     = false;   // True se JSON corrotto o campi fuori range fisico
  bool isStale                  = false;   // True se non arrivano dati da oltre STALE_DATA_TIMEOUT_MS
  unsigned long lastRxMillis    = 0;
  char lastUpdateTimestamp[24]  = "In attesa dati...";
};

struct StationHealth {
  bool received       = false;
  bool parseError     = false;
  bool shtOk          = true;
  bool bmpOk          = true;
  bool rtcOk          = true;
  bool ethOk          = true;
  bool wifiOk         = true;
  bool blynkOk        = true;
};

struct SystemState {
  bool wifiConnected  = false;
  bool mqttConnected  = false;
  bool ntpConfigured  = false;
  bool waitingNtpSync = false;  // True se un dato è arrivato prima che l'NTP finisse di sincronizzare
  bool needsRedraw    = true;
};

// ============================================================================
// 5. ISTANZE GLOBALI
// ============================================================================
U8G2_ST7305_300X400_F_4W_HW_SPI u8g2(U8G2_R1, RLCD_CS_PIN, RLCD_DC_PIN, RLCD_RST_PIN);

WiFiClient    espClient;
PubSubClient  mqttClient(espClient);

WeatherData   weather;
StationHealth stHealth;
SystemState   sysState;

unsigned long lastWifiAttemptMs = 0;
unsigned long lastMqttAttemptMs = 0;

// ============================================================================
// 6. FUNZIONI DI UTILITÀ, ORARIO NTP E VALIDAZIONE ROBUSTA
// ============================================================================

/**
 * @brief Verifica se l'orologio interno ESP32 è stato sincronizzato via NTP (anno >= 2025).
 */
bool isSystemTimeValid(struct tm* outTimeInfo = nullptr) {
  time_t now = time(nullptr);
  if (now < 1735689600) { // 01/01/2025 00:00:00 UTC
    return false;
  }
  struct tm tmp;
  localtime_r(&now, &tmp);
  if (outTimeInfo) {
    *outTimeInfo = tmp;
  }
  return true;
}

/**
 * @brief Salva data e ora correnti ("GG/MM HH:MM") come timestamp dell'ultimo aggiornamento.
 */
void captureUpdateTimestamp() {
  struct tm ti;
  if (isSystemTimeValid(&ti)) {
    snprintf(weather.lastUpdateTimestamp, sizeof(weather.lastUpdateTimestamp),
             "%02d/%02d %02d:%02d",
             ti.tm_mday, ti.tm_mon + 1, ti.tm_hour, ti.tm_min);
    sysState.waitingNtpSync = false;
  } else {
    snprintf(weather.lastUpdateTimestamp, sizeof(weather.lastUpdateTimestamp),
             "Agg. ricevuto");
    sysState.waitingNtpSync = true;
  }
}

/**
 * @brief Estrae e valida un singolo numero float da ArduinoJson v7.
 *        Rifiuta: chiave mancante, stringhe non numeriche, null, NaN, Inf e valori fuori scala fisica.
 */
bool extractValidatedFloat(JsonVariantConst v, float minVal, float maxVal, float& destVal) {
  if (v.isNull()) {
    return false;
  }

  float parsed = NAN;

  if (v.is<float>() || v.is<int>() || v.is<double>()) {
    parsed = v.as<float>();
  } else if (v.is<const char*>()) {
    // Tolleranza extra: se un sensore invia un numero racchiuso tra virgolette (es. "2.3")
    const char* s = v.as<const char*>();
    if (s == nullptr || *s == '\0') return false;
    char* endPtr = nullptr;
    parsed = strtof(s, &endPtr);
    if (endPtr == s || (*endPtr != '\0' && *endPtr != ' ')) {
      return false; // Stringa non numerica (es. "unavailable", "Err")
    }
  } else {
    return false;
  }

  if (isnan(parsed) || isinf(parsed)) {
    return false;
  }
  if (parsed < minVal || parsed > maxVal) {
    return false;
  }

  destVal = parsed;
  return true;
}

/**
 * @brief Confronta lo stato testuale dei sistemi ("Ok") ignorando maiuscole/minuscole e spazi iniziali.
 *        Se la chiave manca o non è una stringa valida, restituisce false per sicurezza.
 */
bool parseStatusOk(JsonVariantConst v) {
  if (!v.is<const char*>()) {
    return false;
  }
  const char* s = v.as<const char*>();
  if (s == nullptr) {
    return false;
  }
  while (*s == ' ') s++; // Salta eventuali spazi iniziali
  return (strncasecmp(s, "ok", 2) == 0 && (s[2] == '\0' || s[2] == ' '));
}

/**
 * @brief Determina il messaggio dinamico per l'angolo in alto a destra secondo la scala di priorità.
 * @param outMsg Buffer di destinazione del testo (max ~24 caratteri per stare comodamente a destra).
 * @param outLen Dimensione buffer.
 * @return true se è un AVVISO/ERRORE (da evidenziare con badge nero), false se è tutto regolare.
 */
bool evaluateTopRightStatus(char* outMsg, size_t outLen) {
  // Priorità 1: Problemi di connettività locale dell'ESP32
  if (!sysState.wifiConnected) {
    snprintf(outMsg, outLen, "WiFi ESP assente");
    return true;
  }
  if (!sysState.mqttConnected) {
    snprintf(outMsg, outLen, "MQTT offline");
    return true;
  }

  // Priorità 2: Mancanza totale o obsolescenza prolungata dei dati meteo
  if (!weather.hasEverReceived) {
    snprintf(outMsg, outLen, "Attesa stazione...");
    return false; // Stato neutro transitorio all'accensione
  }
  if (weather.isStale) {
    snprintf(outMsg, outLen, "Dati non aggiornati");
    return true;
  }

  // Priorità 3: Errori dai sottosistemi della stazione meteo ("wstation/error")
  if (stHealth.received) {
    // Regola specifica richiesta: Wi-Fi ed Ethernet sono ridondanti.
    // Segnaliamo errore rete stazione SOLO se ENTRAMBI sono in errore!
    bool stationNetDown = (!stHealth.ethOk && !stHealth.wifiOk);
    if (stationNetDown) {
      snprintf(outMsg, outLen, "Err: Rete Stazione");
      return true;
    }

    // Verifica singoli moduli della stazione (costruisce lista compatta se più d'uno è in errore)
    if (!stHealth.shtOk || !stHealth.bmpOk || !stHealth.rtcOk || !stHealth.blynkOk) {
      char errList[28] = "Err:";
      if (!stHealth.shtOk)   strncat(errList, " SHT",   sizeof(errList) - strlen(errList) - 1);
      if (!stHealth.bmpOk)   strncat(errList, " BMP",   sizeof(errList) - strlen(errList) - 1);
      if (!stHealth.rtcOk)   strncat(errList, " RTC",   sizeof(errList) - strlen(errList) - 1);
      if (!stHealth.blynkOk) strncat(errList, " BLYNK", sizeof(errList) - strlen(errList) - 1);
      snprintf(outMsg, outLen, "%s", errList);
      return true;
    }

    if (stHealth.parseError) {
      snprintf(outMsg, outLen, "Err: Diag Stazione");
      return true;
    }
  }

  // Priorità 4: Ultimo pacchetto meteo con valori corrotti / fuori scala fisica
  if (weather.lastPacketHadAnomaly) {
    snprintf(outMsg, outLen, "Dato meteo anomalo");
    return true;
  }

  // Priorità 5: Nessuna anomalia rilevata
  snprintf(outMsg, outLen, "E' tutto ok!");
  return false;
}

// ============================================================================
// 7. MODULO GRAFICO (400x300 MONOCROMATICO AD ALTO CONTRASTO)
// ============================================================================

void initDisplay() {
  if (RLCD_TE_PIN >= 0) {
    pinMode(RLCD_TE_PIN, INPUT);
  }
  SPI.begin(RLCD_SCK_PIN, -1, RLCD_MOSI_PIN, RLCD_CS_PIN);
  u8g2.setBusClock(20000000);
  u8g2.begin();
  u8g2.enableUTF8Print();
}

/**
 * @brief Disegna una card metrica con bordo doppio, intestazione nera e valore centrato.
 */
void drawMetricBox(int16_t x, int16_t y, int16_t w, int16_t h, const char* title, const char* value) {
  u8g2.setDrawColor(1);
  u8g2.drawFrame(x, y, w, h);
  u8g2.drawFrame(x + 1, y + 1, w - 2, h - 2);

  const int16_t headerH = 22;
  u8g2.drawBox(x + 2, y + 2, w - 4, headerH);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_helvB10_tf);
  u8g2.drawUTF8(x + 8, y + 18, title);

  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_helvB18_tf);
  int16_t valW      = u8g2.getUTF8Width(value);
  int16_t valAscent = u8g2.getAscent();
  int16_t bodyY     = y + 2 + headerH;
  int16_t bodyH     = h - 4 - headerH;

  int16_t textX = x + (w - valW) / 2;
  int16_t textY = bodyY + (bodyH + valAscent) / 2 - 1;
  u8g2.drawUTF8(textX, textY, value);
}

/**
 * @brief Renderizza l'intera schermata 400x300 e trasferisce il buffer all'ST7305.
 */
void renderDashboard() {
  u8g2.clearBuffer();

  // --------------------------------------------------------------------------
  // 1. HEADER SUPERIORE (y: 0 - 30)
  //    Sinistra: Data e Ora ultimo aggiornamento
  //    Destra:   Stato dinamico prioritario (Badge nero se errore, testo semplice se OK)
  // --------------------------------------------------------------------------
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_helvB10_tf);

  char leftHeader[36];
  if (weather.hasEverReceived) {
    snprintf(leftHeader, sizeof(leftHeader), "Agg: %s", weather.lastUpdateTimestamp);
  } else {
    snprintf(leftHeader, sizeof(leftHeader), "%s", weather.lastUpdateTimestamp);
  }
  u8g2.drawUTF8(8, 20, leftHeader);

  // Calcolo stato dinamico a destra
  char statusMsg[32];
  bool isAlert = evaluateTopRightStatus(statusMsg, sizeof(statusMsg));

  u8g2.setFont(u8g2_font_helvB10_tf);
  int16_t statusW = u8g2.getUTF8Width(statusMsg);

  if (isAlert) {
    // Evidenziazione ad alto contrasto: pillola nera con testo bianco allineata a destra
    int16_t boxW = statusW + 14;
    int16_t boxX = SCREEN_WIDTH - 6 - boxW;
    u8g2.setDrawColor(1);
    u8g2.drawRBox(boxX, 4, boxW, 22, 3);
    u8g2.setDrawColor(0);
    u8g2.drawUTF8(boxX + 7, 20, statusMsg);
    u8g2.setDrawColor(1);
  } else {
    // Tutto regolare ("E' tutto ok!") o attesa iniziale: testo nero pulito allineato a destra
    u8g2.setDrawColor(1);
    u8g2.drawUTF8(SCREEN_WIDTH - 8 - statusW, 20, statusMsg);
  }

  // Linea divisoria orizzontale (spessore 2px su y=29..30)
  u8g2.drawHLine(0, 29, SCREEN_WIDTH);
  u8g2.drawHLine(0, 30, SCREEN_WIDTH);

  // Geometria fissa e stabile per le card centrali (nessun salto di layout)
  const int16_t centerTopY    = 38;
  const int16_t centerBottomY = 212;
  const int16_t centerH       = centerBottomY - centerTopY; // 174 px

  // --------------------------------------------------------------------------
  // 2. AREA CENTRALE SINISTRA: Temperatura molto grande + Dewpoint
  // --------------------------------------------------------------------------
  const int16_t leftX = 8;
  const int16_t leftW = 200;

  u8g2.drawFrame(leftX, centerTopY, leftW, centerH);
  u8g2.drawFrame(leftX + 1, centerTopY + 1, leftW - 2, centerH - 2);

  u8g2.drawBox(leftX + 2, centerTopY + 2, leftW - 4, 22);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_helvB10_tf);
  u8g2.drawUTF8(leftX + 8, centerTopY + 18, "TEMPERATURA");
  u8g2.setDrawColor(1);

  char tempNum[16];
  if (weather.tempOk) {
    // Evita "-0.0" dovuto ad arrotondamenti float intorno allo zero
    float tVal = (fabsf(weather.temperature) < 0.05f) ? 0.0f : weather.temperature;
    snprintf(tempNum, sizeof(tempNum), "%.1f", tVal);
  } else {
    snprintf(tempNum, sizeof(tempNum), "--.-");
  }

  u8g2.setFont(u8g2_font_logisoso42_tn);
  int16_t numW = u8g2.getStrWidth(tempNum);

  u8g2.setFont(u8g2_font_helvB18_tf);
  int16_t unitW = u8g2.getUTF8Width("°C");

  int16_t totalW      = numW + 6 + unitW;
  int16_t startX      = leftX + (leftW - totalW) / 2;
  int16_t dewLineY    = centerTopY + centerH - 32;
  int16_t tempAreaTop = centerTopY + 24;
  int16_t tempAreaH   = dewLineY - tempAreaTop;
  int16_t tempBaseY   = tempAreaTop + (tempAreaH + 42) / 2 - 2;

  u8g2.setFont(u8g2_font_logisoso42_tn);
  u8g2.drawStr(startX, tempBaseY, tempNum);

  u8g2.setFont(u8g2_font_helvB18_tf);
  u8g2.drawUTF8(startX + numW + 6, tempBaseY - 18, "°C");

  u8g2.drawHLine(leftX + 6, dewLineY, leftW - 12);

  char dewStr[32];
  if (weather.dewOk) {
    float dVal = (fabsf(weather.dewpoint) < 0.05f) ? 0.0f : weather.dewpoint;
    snprintf(dewStr, sizeof(dewStr), "Dewpoint: %.1f °C", dVal);
  } else {
    snprintf(dewStr, sizeof(dewStr), "Dewpoint: --.- °C");
  }
  u8g2.setFont(u8g2_font_helvB10_tf);
  int16_t dewW = u8g2.getUTF8Width(dewStr);
  u8g2.drawUTF8(leftX + (leftW - dewW) / 2, dewLineY + 21, dewStr);

  // --------------------------------------------------------------------------
  // 3. AREA CENTRALE DESTRA: Umidita' e Pressione
  // --------------------------------------------------------------------------
  const int16_t rightX = 216;
  const int16_t rightW = 176;
  const int16_t gapY   = 8;
  const int16_t boxH1  = (centerH - gapY) / 2;
  const int16_t boxH2  = centerH - boxH1 - gapY;

  char humStr[24];
  char pressStr[24];

  if (weather.humOk) {
    snprintf(humStr, sizeof(humStr), "%.1f %%", weather.humidity);
  } else {
    snprintf(humStr, sizeof(humStr), "--.- %%");
  }

  if (weather.pressOk) {
    snprintf(pressStr, sizeof(pressStr), "%.1f hPa", weather.pressure);
  } else {
    snprintf(pressStr, sizeof(pressStr), "----.- hPa");
  }

  drawMetricBox(rightX, centerTopY, rightW, boxH1, "UMIDITA'", humStr);
  drawMetricBox(rightX, centerTopY + boxH1 + gapY, rightW, boxH2, "PRESSIONE", pressStr);

  // --------------------------------------------------------------------------
  // 4. AREA INFERIORE (FOOTER): Pioggia e Pioggia 24h
  // --------------------------------------------------------------------------
  const int16_t footY = 220;
  const int16_t footH = 72;
  const int16_t gapX  = 8;
  const int16_t footW = (SCREEN_WIDTH - 16 - gapX) / 2;

  char rainStr[24];
  char rainDailyStr[24];

  if (weather.rainOk) {
    snprintf(rainStr, sizeof(rainStr), "%.1f mm", weather.watermm);
  } else {
    snprintf(rainStr, sizeof(rainStr), "-.- mm");
  }

  if (weather.rainDailyOk) {
    snprintf(rainDailyStr, sizeof(rainDailyStr), "%.1f mm", weather.watermmdaily);
  } else {
    snprintf(rainDailyStr, sizeof(rainDailyStr), "-.- mm");
  }

  drawMetricBox(8, footY, footW, footH, "PIOGGIA", rainStr);
  drawMetricBox(8 + footW + gapX, footY, footW, footH, "PIOGGIA 24H", rainDailyStr);

  u8g2.sendBuffer();
}

// ============================================================================
// 8. GESTIONE MESSAGGI MQTT (METEO + DIAGNOSTICA STAZIONE)
// ============================================================================

void processWeatherPayload(const byte* payload, unsigned int length) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload, length);

  if (err || !doc.is<JsonObjectConst>()) {
    Serial.printf("[METEO] JSON non valido: %s\n", err.c_str());
    weather.lastPacketHadAnomaly = true;
    sysState.needsRedraw = true;
    return;
  }

  JsonObjectConst root = doc.as<JsonObjectConst>();
  float val = 0.0f;
  bool anyFieldValid   = false;
  bool anyFieldInvalid = false;

  // Validazione indipendente di ogni campo: se un sensore fallisce, gli altri continuano a funzionare!
  if (extractValidatedFloat(root["temperature"], MIN_TEMP_C, MAX_TEMP_C, val)) {
    weather.temperature = val;
    weather.tempOk      = true;
    anyFieldValid       = true;
  } else {
    weather.tempOk      = false;
    anyFieldInvalid     = true;
  }

  if (extractValidatedFloat(root["humidity"], MIN_HUM_PCT, MAX_HUM_PCT, val)) {
    weather.humidity = val;
    weather.humOk    = true;
    anyFieldValid    = true;
  } else {
    weather.humOk    = false;
    anyFieldInvalid  = true;
  }

  if (extractValidatedFloat(root["dewpoint"], MIN_DEW_C, MAX_DEW_C, val)) {
    weather.dewpoint = val;
    weather.dewOk    = true;
    anyFieldValid    = true;
  } else {
    weather.dewOk    = false;
    anyFieldInvalid  = true;
  }

  if (extractValidatedFloat(root["pressure"], MIN_PRESS_HPA, MAX_PRESS_HPA, val)) {
    weather.pressure = val;
    weather.pressOk  = true;
    anyFieldValid    = true;
  } else {
    weather.pressOk  = false;
    anyFieldInvalid  = true;
  }

  if (extractValidatedFloat(root["watermm"], MIN_RAIN_MM, MAX_RAIN_MM, val)) {
    weather.watermm = val;
    weather.rainOk  = true;
    anyFieldValid   = true;
  } else {
    weather.rainOk  = false;
    anyFieldInvalid = true;
  }

  if (extractValidatedFloat(root["watermmdaily"], MIN_RAIN_MM, MAX_RAIN_MM, val)) {
    weather.watermmdaily = val;
    weather.rainDailyOk  = true;
    anyFieldValid        = true;
  } else {
    weather.rainDailyOk  = false;
    anyFieldInvalid      = true;
  }

  if (anyFieldValid) {
    weather.hasEverReceived = true;
    weather.isStale         = false;
    weather.lastRxMillis    = millis();
    captureUpdateTimestamp();
  }

  weather.lastPacketHadAnomaly = anyFieldInvalid;
  sysState.needsRedraw         = true;

  Serial.printf("[METEO] Aggiornato (%s) | Anomalie=%d\n",
                weather.lastUpdateTimestamp, weather.lastPacketHadAnomaly);
}

void processStationErrorPayload(const byte* payload, unsigned int length) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload, length);

  // Salva stato precedente per ridisegnare il display SOLO se cambia davvero qualcosa!
  StationHealth prev = stHealth;

  if (err || !doc.is<JsonObjectConst>()) {
    Serial.printf("[DIAG] JSON wstation/error corrotto: %s\n", err.c_str());
    stHealth.received   = true;
    stHealth.parseError = true;
  } else {
    JsonObjectConst root = doc.as<JsonObjectConst>();
    stHealth.received    = true;
    stHealth.parseError  = false;

    stHealth.shtOk   = parseStatusOk(root["shtstatus"]);
    stHealth.bmpOk   = parseStatusOk(root["bmpstatus"]);
    stHealth.rtcOk   = parseStatusOk(root["rtcstatus"]);
    stHealth.ethOk   = parseStatusOk(root["ethstatus"]);
    stHealth.wifiOk  = parseStatusOk(root["wifistatus"]);
    stHealth.blynkOk = parseStatusOk(root["blynkstatus"]);

    Serial.printf("[DIAG] SHT=%d BMP=%d RTC=%d ETH=%d WIFI=%d BLYNK=%d\n",
                  stHealth.shtOk, stHealth.bmpOk, stHealth.rtcOk,
                  stHealth.ethOk, stHealth.wifiOk, stHealth.blynkOk);
  }

  // Confronta se lo stato diagnostico è variato rispetto al precedente (risparmio refresh display)
  bool changed = (prev.received   != stHealth.received)   ||
                 (prev.parseError != stHealth.parseError) ||
                 (prev.shtOk      != stHealth.shtOk)      ||
                 (prev.bmpOk      != stHealth.bmpOk)      ||
                 (prev.rtcOk      != stHealth.rtcOk)      ||
                 (prev.ethOk      != stHealth.ethOk)      ||
                 (prev.wifiOk     != stHealth.wifiOk)     ||
                 (prev.blynkOk    != stHealth.blynkOk);

  if (changed) {
    sysState.needsRedraw = true;
  }
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  if (topic == nullptr || payload == nullptr || length == 0 || length > 1024) {
    Serial.println("[MQTT] Pacchetto scartato (vuoto o >1024 byte).");
    return;
  }

  if (strcmp(topic, MQTT_WEATHER_TOPIC) == 0) {
    processWeatherPayload(payload, length);
  } else if (strcmp(topic, MQTT_ERROR_TOPIC) == 0) {
    processStationErrorPayload(payload, length);
  }
}

// ============================================================================
// 9. MACCHINE A STATI NON BLOCCANTI (WI-FI, NTP, MQTT, WATCHDOG DATI)
// ============================================================================

void handleWiFiAndNtp() {
  bool connectedNow = (WiFi.status() == WL_CONNECTED);

  if (connectedNow != sysState.wifiConnected) {
    sysState.wifiConnected = connectedNow;
    sysState.needsRedraw   = true;

    if (connectedNow) {
      Serial.printf("[WIFI] Connesso! IP: %s\n", WiFi.localIP().toString().c_str());
      if (!sysState.ntpConfigured) {
        configTzTime(NTP_TIMEZONE, NTP_SERVER_1, NTP_SERVER_2);
        sysState.ntpConfigured = true;
        Serial.println("[NTP] Sincronizzazione oraria avviata (CET/CEST).");
      }
    } else {
      Serial.println("[WIFI] Connessione persa!");
      sysState.mqttConnected = false;
    }
  }

  // Se il primo pacchetto MQTT (es. retained) è arrivato pochi istanti prima del sync NTP,
  // aggiorna una sola volta l'etichetta appena l'orario diventa disponibile.
  if (sysState.waitingNtpSync && isSystemTimeValid()) {
    captureUpdateTimestamp();
    sysState.needsRedraw = true;
  }

  if (!connectedNow) {
    unsigned long now = millis();
    if (now - lastWifiAttemptMs >= WIFI_RETRY_INTERVAL_MS) {
      lastWifiAttemptMs = now;
      Serial.printf("[WIFI] Tentativo connessione a '%s'...\n", WIFI_SSID);
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }
}

void handleMqtt() {
  if (!sysState.wifiConnected) {
    return;
  }

  bool connectedNow = mqttClient.connected();

  if (connectedNow != sysState.mqttConnected) {
    sysState.mqttConnected = connectedNow;
    sysState.needsRedraw   = true;
    if (!connectedNow) {
      Serial.println("[MQTT] Disconnesso dal broker.");
    }
  }

  if (connectedNow) {
    mqttClient.loop();
    return;
  }

  unsigned long now = millis();
  if (now - lastMqttAttemptMs >= MQTT_RETRY_INTERVAL_MS) {
    lastMqttAttemptMs = now;
    Serial.printf("[MQTT] Connessione a %s:%u...\n", MQTT_SERVER, MQTT_PORT);

    String clientId = String(MQTT_CLIENTID) + "_" + String((uint32_t)ESP.getEfuseMac(), HEX);
    bool ok = false;

    if (strlen(MQTT_USER) > 0) {
      ok = mqttClient.connect(clientId.c_str(), MQTT_USER, MQTT_PASS);
    } else {
      ok = mqttClient.connect(clientId.c_str());
    }

    if (ok) {
      Serial.println("[MQTT] Connesso! Sottoscrizione ai topic...");
      mqttClient.subscribe(MQTT_WEATHER_TOPIC);
      mqttClient.subscribe(MQTT_ERROR_TOPIC);
      sysState.mqttConnected = true;
      sysState.needsRedraw   = true;
    } else {
      Serial.printf("[MQTT] Fallito (rc=%d). Riprovo tra %lu s\n",
                    mqttClient.state(), MQTT_RETRY_INTERVAL_MS / 1000UL);
    }
  }
}

/**
 * @brief Watchdog silenzioso: se la stazione meteo smette di trasmettere per >35 minuti,
 *        aggiorna UNA SOLA VOLTA la barra in alto a destra mostrando "Dati non aggiornati".
 */
void handleStaleDataWatchdog() {
  if (!weather.hasEverReceived || weather.isStale) {
    return;
  }
  if (millis() - weather.lastRxMillis >= STALE_DATA_TIMEOUT_MS) {
    Serial.println("[WATCHDOG] Nessun dato meteo da oltre 35 minuti!");
    weather.isStale      = true;
    sysState.needsRedraw = true;
  }
}

// ============================================================================
// 10. SETUP & LOOP PRINCIPALE
// ============================================================================
void setup() {
  Serial.begin(115200);
  unsigned long tStart = millis();
  while (!Serial && (millis() - tStart < 1500)) {
    yield();
  }
  Serial.println("\n=== Waveshare ESP32-S3-RLCD-4.2 Weather & Health Monitor ===");

  // 1. Inizializza display RLCD e disegna schermata d'avvio
  initDisplay();
  renderDashboard();
  sysState.needsRedraw = false;

  // 2. Avvia Wi-Fi non bloccante
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  lastWifiAttemptMs = millis();

  // 3. Configura MQTT con buffer capiente e timeout breve
  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setSocketTimeout(2);
  mqttClient.setBufferSize(1024);
  mqttClient.setCallback(onMqttMessage);
}

void loop() {
  handleWiFiAndNtp();
  handleMqtt();
  handleStaleDataWatchdog();

  // Aggiorna l'RLCD ESCLUSIVAMENTE quando c'è un nuovo dato o cambia uno stato reale
  if (sysState.needsRedraw) {
    sysState.needsRedraw = false;
    renderDashboard();
  }
}