/**
 * @file WDisplay.ino
 * @brief Dashboard Meteo MQTT (Home Assistant) per Waveshare ESP32-S3-RLCD-4.2
 * @details Verificato su documentazione ufficiale Waveshare ESP32-S3-RLCD-4.2:
 *          - Pinout SPI ST7305: SCK=11, MOSI=12, DC=5, CS=40, RST=41, TE=6
 *          - Driver nativo U8g2 (>= v2.36.18): U8G2_ST7305_300X400_F_4W_HW_SPI
 *          - Rotazione U8G2_R1 per layout Landscape 400x300 pixel
 *          - Gestione Wi-Fi e MQTT 100% non bloccante (millis) + ArduinoJson v7
 */

#include <Arduino.h>
#include <WiFi.h>
#include <SPI.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <U8g2lib.h>

// ============================================================================
// 1. CONFIGURAZIONE CREDENZIALI WI-FI & MQTT (DA PERSONALIZZARE)
// ============================================================================
const char* WIFI_SSID     = "IL_TUO_WIFI_SSID";
const char* WIFI_PASS     = "LA_TUA_WIFI_PASSWORD";

const char* MQTT_SERVER   = "192.168.1.100";       // IP broker MQTT Home Assistant
const uint16_t MQTT_PORT  = 1883;
const char* MQTT_USER     = "mqtt_user";           // Lasciare "" se senza autenticazione
const char* MQTT_PASS     = "mqtt_password";       // Lasciare "" se senza autenticazione
const char* MQTT_TOPIC    = "homeassistant/weather/outdoor";
const char* MQTT_CLIENTID = "ESP32S3_RLCD_42";

// ============================================================================
// 2. PINOUT UFFICIALE WAVESHARE ESP32-S3-RLCD-4.2 (VERIFICATO DA SCHEMATICO)
// ============================================================================
// Fonte: https://docs.waveshare.com/ESP32-Peripheral-Tutorials/Display/RLCD
#define RLCD_SCK_PIN    11    // LCD SPI Clock
#define RLCD_MOSI_PIN   12    // LCD SPI MOSI (Data)
#define RLCD_DC_PIN     5     // LCD Data/Command
#define RLCD_CS_PIN     40    // LCD Chip Select
#define RLCD_RST_PIN    41    // LCD Hardware Reset
#define RLCD_TE_PIN     6     // LCD Tearing Effect (opzionale)

// Risoluzione logica in Landscape (con rotazione U8G2_R1 da 300x400 -> 400x300)
#define SCREEN_WIDTH    400
#define SCREEN_HEIGHT   300

// Intervalli di riconnessione non bloccanti
const unsigned long WIFI_RETRY_INTERVAL_MS = 10000UL;
const unsigned long MQTT_RETRY_INTERVAL_MS = 5000UL;

// ============================================================================
// 3. STRUTTURE DATI APPLICATIVE
// ============================================================================
struct WeatherData {
  float temperature   = 0.0f;
  float humidity      = 0.0f;
  float dewpoint      = 0.0f;
  float pressure      = 0.0f;
  float watermm       = 0.0f;
  float watermmdaily  = 0.0f;
  bool  valid         = false;           // True dopo la prima lettura MQTT valida
  bool  parseError    = false;           // True se l'ultimo JSON ricevuto era invalido
  unsigned long lastUpdateMillis = 0;    // istante millis() dell'ultimo pacchetto valido
};

struct SystemState {
  bool wifiConnected  = false;
  bool mqttConnected  = false;
  bool needsRedraw    = true;            // Forza il disegno all'avvio
};

// ============================================================================
// 4. ISTANZE HARDWARE & RETE
// ============================================================================
// Costruttore nativo ST7305 Full-Buffer (15 KB RAM), Hardware SPI 4-wire.
// U8G2_R1 ruota il pannello nativo 300x400 in Landscape 400x300.
// (Se desideri capovolgere lo schermo di 180°, sostituisci U8G2_R1 con U8G2_R3).
U8G2_ST7305_300X400_F_4W_HW_SPI u8g2(U8G2_R1, RLCD_CS_PIN, RLCD_DC_PIN, RLCD_RST_PIN);

WiFiClient   espClient;
PubSubClient mqttClient(espClient);

WeatherData  weather;
SystemState  sysState;

unsigned long lastWifiAttemptMs = 0;
unsigned long lastMqttAttemptMs = 0;

// ============================================================================
// 5. MODULO GRAFICO (SEPARATO DALLA LOGICA DI RETE)
//    In U8g2 su ST7305 RLCD:
//    - clearBuffer() riempie lo sfondo di BIANCO (pixel riflettenti = 0)
//    - setDrawColor(1) disegna in NERO (pixel attivi = 1)
//    - setDrawColor(0) disegna in BIANCO (per testo invertito su barra nera)
// ============================================================================

/**
 * @brief Inizializza il bus SPI rimappato dell'ESP32-S3 e il controller ST7305.
 */
void initDisplay() {
  if (RLCD_TE_PIN >= 0) {
    pinMode(RLCD_TE_PIN, INPUT);
  }

  // OBBLIGATORIO su ESP32-S3: rimappa l'SPI hardware sui GPIO 11/12/40 PRIMA di u8g2.begin()
  SPI.begin(RLCD_SCK_PIN, -1, RLCD_MOSI_PIN, RLCD_CS_PIN);

  // Clock SPI a 20 MHz (entro il limite max di 33 MHz del datasheet ST7305)
  u8g2.setBusClock(20000000);
  u8g2.begin();
  u8g2.enableUTF8Print();
}

/**
 * @brief Disegna una stringa allineata al bordo destro xRight.
 */
void drawRightString(int16_t xRight, int16_t yBaseline, const char* str) {
  int16_t w = u8g2.getUTF8Width(str);
  u8g2.drawUTF8(xRight - w, yBaseline, str);
}

/**
 * @brief Disegna un riquadro ad alto contrasto con bordo doppio, barra titolo nera e valore centrato.
 */
void drawMetricBox(int16_t x, int16_t y, int16_t w, int16_t h, const char* title, const char* value) {
  // Doppio bordo nero da 2px per massima leggibilità su display riflettente
  u8g2.setDrawColor(1);
  u8g2.drawFrame(x, y, w, h);
  u8g2.drawFrame(x + 1, y + 1, w - 2, h - 2);

  // Barra superiore nera con titolo bianco ad alto contrasto
  const int16_t headerH = 22;
  u8g2.drawBox(x + 2, y + 2, w - 4, headerH);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_helvB10_tf);
  u8g2.drawUTF8(x + 8, y + 18, title);

  // Valore nero centrato nello spazio bianco rimanente
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_helvB18_tf);
  int16_t valW = u8g2.getUTF8Width(value);
  int16_t valAscent = u8g2.getAscent();
  int16_t bodyY = y + 2 + headerH;
  int16_t bodyH = h - 4 - headerH;

  int16_t textX = x + (w - valW) / 2;
  int16_t textY = bodyY + (bodyH + valAscent) / 2 - 1;
  u8g2.drawUTF8(textX, textY, value);
}

/**
 * @brief Formatta la stringa del tempo trascorso dall'ultimo aggiornamento MQTT.
 */
void formatLastUpdate(char* buf, size_t len) {
  if (!weather.valid) {
    snprintf(buf, len, "Agg: --");
    return;
  }
  unsigned long sec = (millis() - weather.lastUpdateMillis) / 1000UL;
  if (sec < 60UL) {
    snprintf(buf, len, "Agg: %lus fa", sec);
  } else if (sec < 3600UL) {
    snprintf(buf, len, "Agg: %lum fa", sec / 60UL);
  } else {
    snprintf(buf, len, "Agg: %luh fa", sec / 3600UL);
  }
}

/**
 * @brief Renderizza l'intero layout 400x300 nel framebuffer e lo invia via SPI all'RLCD.
 */
void renderDashboard() {
  u8g2.clearBuffer(); // Sfondo bianco riflettente

  // --------------------------------------------------------------------------
  // 1. HEADER (y: 0 - 30)
  // --------------------------------------------------------------------------
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_helvB10_tf);

  if (!sysState.wifiConnected) {
    u8g2.drawUTF8(8, 20, "WIFI: DISCONNESSO");
  } else if (!sysState.mqttConnected) {
    u8g2.drawUTF8(8, 20, "WIFI: OK | MQTT: DISCONNESSO");
  } else if (weather.parseError) {
    u8g2.drawUTF8(8, 20, "WIFI: OK | MQTT: ERRORE JSON");
  } else {
    u8g2.drawUTF8(8, 20, "WIFI: OK | MQTT: CONNESSO");
  }

  char updBuf[32];
  formatLastUpdate(updBuf, sizeof(updBuf));
  u8g2.setFont(u8g2_font_helvR10_tf);
  drawRightString(SCREEN_WIDTH - 8, 20, updBuf);

  // Linea orizzontale di separazione Header (spessore 2 pixel a y=29..30)
  u8g2.drawHLine(0, 29, SCREEN_WIDTH);
  u8g2.drawHLine(0, 30, SCREEN_WIDTH);

  // Eventuale banner d'avviso ad alto contrasto se Wi-Fi o MQTT sono assenti
  int16_t centerTopY = 38;
  if (!sysState.wifiConnected || !sysState.mqttConnected) {
    u8g2.drawBox(8, 35, SCREEN_WIDTH - 16, 20);
    u8g2.setDrawColor(0);
    u8g2.setFont(u8g2_font_helvB10_tf);
    if (!sysState.wifiConnected) {
      u8g2.drawUTF8(16, 50, "ATTENZIONE: Riconnessione Wi-Fi in corso...");
    } else {
      u8g2.drawUTF8(16, 50, "ATTENZIONE: Broker MQTT Home Assistant offline");
    }
    u8g2.setDrawColor(1);
    centerTopY = 61;
  }

  const int16_t centerBottomY = 212;
  const int16_t centerH       = centerBottomY - centerTopY;

  // --------------------------------------------------------------------------
  // 2. AREA CENTRALE SINISTRA: Temperatura molto grande (°C) + Dewpoint sotto
  //    x = 8, larghezza = 200
  // --------------------------------------------------------------------------
  const int16_t leftX = 8;
  const int16_t leftW = 200;

  // Cornice doppia
  u8g2.drawFrame(leftX, centerTopY, leftW, centerH);
  u8g2.drawFrame(leftX + 1, centerTopY + 1, leftW - 2, centerH - 2);

  // Barra titolo nera
  u8g2.drawBox(leftX + 2, centerTopY + 2, leftW - 4, 22);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_helvB10_tf);
  u8g2.drawUTF8(leftX + 8, centerTopY + 18, "TEMPERATURA");
  u8g2.setDrawColor(1);

  // Stringa numerica Temperatura (1 decimale)
  char tempNum[16];
  if (weather.valid) {
    snprintf(tempNum, sizeof(tempNum), "%.1f", weather.temperature);
  } else {
    snprintf(tempNum, sizeof(tempNum), "--.-");
  }

  // Font numerico grande (42 px di altezza, nitidissimo su 400x300) + unità °C
  u8g2.setFont(u8g2_font_logisoso42_tn);
  int16_t numW = u8g2.getStrWidth(tempNum);

  u8g2.setFont(u8g2_font_helvB18_tf);
  int16_t unitW = u8g2.getUTF8Width("°C");

  int16_t totalW   = numW + 6 + unitW;
  int16_t startX   = leftX + (leftW - totalW) / 2;
  int16_t dewLineY = centerTopY + centerH - 32;
  int16_t tempAreaTop = centerTopY + 24;
  int16_t tempAreaH   = dewLineY - tempAreaTop;
  int16_t tempBaseY   = tempAreaTop + (tempAreaH + 42) / 2 - 2;

  u8g2.setFont(u8g2_font_logisoso42_tn);
  u8g2.drawStr(startX, tempBaseY, tempNum);

  // Simbolo °C affiancato in alto a destra rispetto alle cifre grandi
  u8g2.setFont(u8g2_font_helvB18_tf);
  u8g2.drawUTF8(startX + numW + 6, tempBaseY - 18, "°C");

  // Separatore orizzontale e Dewpoint subito sotto
  u8g2.drawHLine(leftX + 6, dewLineY, leftW - 12);

  char dewStr[32];
  if (weather.valid) {
    snprintf(dewStr, sizeof(dewStr), "Dewpoint: %.1f °C", weather.dewpoint);
  } else {
    snprintf(dewStr, sizeof(dewStr), "Dewpoint: --.- °C");
  }
  u8g2.setFont(u8g2_font_helvB10_tf);
  int16_t dewW = u8g2.getUTF8Width(dewStr);
  u8g2.drawUTF8(leftX + (leftW - dewW) / 2, dewLineY + 21, dewStr);

  // --------------------------------------------------------------------------
  // 3. AREA CENTRALE DESTRA: Due riquadri impilati (Umidita' e Pressione)
  //    x = 216, larghezza = 176
  // --------------------------------------------------------------------------
  const int16_t rightX = 216;
  const int16_t rightW = 176;
  const int16_t gapY   = 8;
  const int16_t boxH1  = (centerH - gapY) / 2;
  const int16_t boxH2  = centerH - boxH1 - gapY;

  char humStr[24];
  char pressStr[24];
  if (weather.valid) {
    snprintf(humStr,   sizeof(humStr),   "%.1f %%",  weather.humidity);
    snprintf(pressStr, sizeof(pressStr), "%.1f hPa", weather.pressure);
  } else {
    snprintf(humStr,   sizeof(humStr),   "--.- %%");
    snprintf(pressStr, sizeof(pressStr), "----.- hPa");
  }

  drawMetricBox(rightX, centerTopY, rightW, boxH1, "UMIDITA'", humStr);
  drawMetricBox(rightX, centerTopY + boxH1 + gapY, rightW, boxH2, "PRESSIONE", pressStr);

  // --------------------------------------------------------------------------
  // 4. AREA INFERIORE (FOOTER): Due riquadri affiancati (Pioggia e Pioggia 24h)
  //    y = 220..292 (altezza 72 px)
  // --------------------------------------------------------------------------
  const int16_t footY = 220;
  const int16_t footH = 72;
  const int16_t gapX  = 8;
  const int16_t footW = (SCREEN_WIDTH - 16 - gapX) / 2; // 188 px per riquadro

  char rainStr[24];
  char rainDailyStr[24];
  if (weather.valid) {
    snprintf(rainStr,      sizeof(rainStr),      "%.1f mm", weather.watermm);
    snprintf(rainDailyStr, sizeof(rainDailyStr), "%.1f mm", weather.watermmdaily);
  } else {
    snprintf(rainStr,      sizeof(rainStr),      "-.- mm");
    snprintf(rainDailyStr, sizeof(rainDailyStr), "-.- mm");
  }

  drawMetricBox(8, footY, footW, footH, "PIOGGIA", rainStr);
  drawMetricBox(8 + footW + gapX, footY, footW, footH, "PIOGGIA 24H", rainDailyStr);

  // Invia l'intero framebuffer all'ST7305
  u8g2.sendBuffer();
}

// ============================================================================
// 6. LOGICA DI RETE E PARSING JSON (100% NON BLOCCANTE)
// ============================================================================

/**
 * @brief Callback MQTT: parsing protetto con ArduinoJson v7.
 */
void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  Serial.printf("[MQTT] Ricevuti %u byte su '%s'\n", length, topic);

  if (length == 0 || length > 1024) {
    Serial.println("[JSON] Payload vuoto o fuori limite.");
    weather.parseError   = true;
    sysState.needsRedraw = true;
    return;
  }

  JsonDocument doc;
  DeserializationError error = deserializeJson(doc, payload, length);

  if (error) {
    Serial.printf("[JSON] Errore deserializeJson: %s\n", error.c_str());
    weather.parseError   = true;
    sysState.needsRedraw = true;
    return;
  }

  weather.temperature  = doc["temperature"]  | weather.temperature;
  weather.humidity     = doc["humidity"]     | weather.humidity;
  weather.dewpoint     = doc["dewpoint"]     | weather.dewpoint;
  weather.pressure     = doc["pressure"]     | weather.pressure;
  weather.watermm      = doc["watermm"]      | weather.watermm;
  weather.watermmdaily = doc["watermmdaily"] | weather.watermmdaily;

  weather.valid            = true;
  weather.parseError       = false;
  weather.lastUpdateMillis = millis();

  Serial.printf("[DATI] T=%.1f°C | RH=%.1f%% | DP=%.1f°C | P=%.1fhPa | R=%.1f/%.1fmm\n",
                weather.temperature, weather.humidity, weather.dewpoint,
                weather.pressure, weather.watermm, weather.watermmdaily);

  // Aggiorna lo schermo all'arrivo di nuovi dati MQTT
  sysState.needsRedraw = true;
}

/**
 * @brief Macchina a stati Wi-Fi non bloccante basata su millis().
 */
void handleWiFi() {
  bool connectedNow = (WiFi.status() == WL_CONNECTED);

  if (connectedNow != sysState.wifiConnected) {
    sysState.wifiConnected = connectedNow;
    sysState.needsRedraw   = true;

    if (connectedNow) {
      Serial.printf("[WIFI] Connesso! IP: %s\n", WiFi.localIP().toString().c_str());
    } else {
      Serial.println("[WIFI] Disconnesso!");
      sysState.mqttConnected = false;
    }
  }

  if (!connectedNow) {
    unsigned long now = millis();
    if (now - lastWifiAttemptMs >= WIFI_RETRY_INTERVAL_MS) {
      lastWifiAttemptMs = now;
      Serial.printf("[WIFI] Riconnessione a '%s'...\n", WIFI_SSID);
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }
}

/**
 * @brief Macchina a stati MQTT non bloccante basata su millis().
 */
void handleMqtt() {
  if (!sysState.wifiConnected) {
    return;
  }

  bool connectedNow = mqttClient.connected();

  if (connectedNow != sysState.mqttConnected) {
    sysState.mqttConnected = connectedNow;
    sysState.needsRedraw   = true;
    if (!connectedNow) {
      Serial.println("[MQTT] Connessione al broker persa.");
    }
  }

  if (connectedNow) {
    mqttClient.loop();
    return;
  }

  unsigned long now = millis();
  if (now - lastMqttAttemptMs >= MQTT_RETRY_INTERVAL_MS) {
    lastMqttAttemptMs = now;
    Serial.printf("[MQTT] Tentativo connessione a %s:%u...\n", MQTT_SERVER, MQTT_PORT);

    String clientId = String(MQTT_CLIENTID) + "_" + String((uint32_t)ESP.getEfuseMac(), HEX);
    bool connected = false;

    if (strlen(MQTT_USER) > 0) {
      connected = mqttClient.connect(clientId.c_str(), MQTT_USER, MQTT_PASS);
    } else {
      connected = mqttClient.connect(clientId.c_str());
    }

    if (connected) {
      Serial.println("[MQTT] Connesso al broker!");
      mqttClient.subscribe(MQTT_TOPIC);
      Serial.printf("[MQTT] Sottoscritto a: %s\n", MQTT_TOPIC);
      sysState.mqttConnected = true;
      sysState.needsRedraw   = true;
    } else {
      Serial.printf("[MQTT] Errore rc=%d. Nuovo tentativo tra %lu s\n",
                    mqttClient.state(), MQTT_RETRY_INTERVAL_MS / 1000UL);
    }
  }
}

// ============================================================================
// 7. SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  unsigned long tStart = millis();
  while (!Serial && (millis() - tStart < 1500)) {
    yield();
  }
  Serial.println("\n=== Waveshare ESP32-S3-RLCD-4.2 Weather Station ===");

  // 1. Avvio display RLCD ST7305 con pinout ufficiale e primo disegno immediato
  initDisplay();
  renderDashboard();
  sysState.needsRedraw = false;

  // 2. Avvio connessione Wi-Fi non bloccante
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  lastWifiAttemptMs = millis();

  // 3. Configurazione broker MQTT
  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setSocketTimeout(2);
  mqttClient.setBufferSize(512);
  mqttClient.setCallback(onMqttMessage);
}

void loop() {
  handleWiFi();
  handleMqtt();

  // Ridisegna lo schermo SOLO su cambio stato rete o nuovo payload MQTT
  if (sysState.needsRedraw) {
    sysState.needsRedraw = false;
    renderDashboard();
  }
}