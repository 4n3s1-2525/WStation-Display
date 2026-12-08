/**
 * @file WDisplay.ino
 * @brief Firmware High-Reliability 24/7 per Waveshare ESP32-S3-RLCD-4.2
 * @details
 *  - Auto-ritorno automatico a Pagina 1 (Meteo) dopo 60s di permanenza su Pagina 2
 *  - Aggiornamento firmware locale via Wi-Fi con ArduinoOTA (password + mDNS + UI dedicata)
 *  - Zero allocazioni dinamiche String, Hardware WDT sicuro, Auto-Recovery Wi-Fi
 */

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <SPI.h>
#include <time.h>
#include <math.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <U8g2lib.h>
#include <esp_task_wdt.h>
#include <esp_idf_version.h>

// ============================================================================
// 1. CONFIGURAZIONE UTENTE (WI-FI, MQTT, OTA, NTP, TEMPISTICHE)
// ============================================================================
const char* WIFI_SSID          = "IL_TUO_WIFI_SSID";
const char* WIFI_PASS          = "LA_TUA_WIFI_PASSWORD";

const char* MQTT_SERVER        = "192.168.1.100";
const uint16_t MQTT_PORT       = 1883;
const char* MQTT_USER          = "mqtt_user";           // "" se non usato
const char* MQTT_PASS          = "mqtt_password";       // "" se non usato
const char* MQTT_CLIENT_PREFIX = "ESP32S3_RLCD";

// Configurazione OTA Locale (Arduino IDE -> Strumenti -> Porta -> wdisplay-rlcd.local)
const char* OTA_HOSTNAME       = "wdisplay-rlcd";
const char* OTA_PASSWORD       = "CambiaQuestaPasswordOTA!";

// Topic MQTT sottoscritti
const char* MQTT_WEATHER_TOPIC = "homeassistant/weather/outdoor";
const char* MQTT_ERROR_TOPIC   = "wstation/error";

// Fuso orario Italia (CET/CEST automatico)
const char* NTP_TIMEZONE       = "CET-1CEST,M3.5.0/2,M10.5.0/3";
const char* NTP_SERVER_1       = "pool.ntp.org";
const char* NTP_SERVER_2       = "time.inrim.it";

// Tempistiche (aritmetica unsigned anti-overflow 49.7 giorni)
const uint32_t PAGE2_AUTO_RETURN_MS        = 60UL * 1000UL;       // Ritorno a Pagina 1 dopo 60s
const uint32_t WIFI_RETRY_INTERVAL_MS      = 10000UL;
const uint32_t MQTT_RETRY_INTERVAL_MS      = 5000UL;
const uint32_t STALE_DATA_TIMEOUT_MS       = 35UL * 60UL * 1000UL;
const uint32_t DISPLAY_REINIT_INTERVAL_MS  = 24UL * 3600UL * 1000UL;
const uint8_t  WIFI_MAX_FAILS_BEFORE_RESET = 18;
const uint32_t WDT_TIMEOUT_SECONDS         = 15;

// ============================================================================
// 2. PINOUT UFFICIALE WAVESHARE ESP32-S3-RLCD-4.2
// ============================================================================
#define RLCD_SCK_PIN    11
#define RLCD_MOSI_PIN   12
#define RLCD_DC_PIN     5
#define RLCD_CS_PIN     40
#define RLCD_RST_PIN    41
#define RLCD_TE_PIN     6

#define BTN_KEY_PIN     18
#define BTN_BOOT_PIN    0

#define SCREEN_WIDTH    400
#define SCREEN_HEIGHT   300

// ============================================================================
// 3. LIMITI FISICI DI VALIDAZIONE SENSORI (SANITY CHECK)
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
// 4. STRUTTURE DATI STATICHE
// ============================================================================
enum UiPage : uint8_t {
  PAGE_WEATHER     = 0,
  PAGE_DIAGNOSTICS = 1,
  PAGE_COUNT       = 2
};

struct ButtonTracker {
  uint8_t  pin;
  bool     stableState    = HIGH;
  bool     lastRawState   = HIGH;
  bool     longPressFired = false;
  uint32_t lastDebounceMs = 0;
  uint32_t pressStartMs   = 0;
};

struct WeatherData {
  float temperature   = 0.0f;
  float humidity      = 0.0f;
  float dewpoint      = 0.0f;
  float pressure      = 0.0f;
  float watermm       = 0.0f;
  float watermmdaily  = 0.0f;

  bool tempOk         = false;
  bool humOk          = false;
  bool dewOk          = false;
  bool pressOk        = false;
  bool rainOk         = false;
  bool rainDailyOk    = false;

  bool hasEverReceived          = false;
  bool lastPacketHadAnomaly     = false;
  bool isStale                  = false;
  uint32_t lastRxMillis         = 0;

  bool     hasPrevRainRx        = false;
  uint32_t prevRainRxMillis     = 0;
  time_t   prevRainEpoch        = 0;
  char     rainCardTitle[28]    = "PIOGGIA";

  char lastUpdateTimestamp[24]  = "In attesa dati...";
};

struct StationHealth {
  bool received                 = false;
  bool parseError               = false;
  bool shtOk                    = true;
  bool bmpOk                    = true;
  bool rtcOk                    = true;
  bool ethOk                    = true;
  bool wifiOk                   = true;
  bool blynkOk                  = true;

  char shtRaw[12]               = "--";
  char bmpRaw[12]               = "--";
  char rtcRaw[12]               = "--";
  char ethRaw[12]               = "--";
  char wifiRaw[12]              = "--";
  char blynkRaw[12]             = "--";
  char lastDiagTimestamp[24]    = "Mai ricevuto";
};

struct SystemState {
  bool     wifiConnected        = false;
  bool     mqttConnected        = false;
  bool     otaInitialized       = false;
  bool     otaInProgress        = false;
  bool     ntpConfigured        = false;
  bool     waitingNtpSync       = false;
  bool     needsRedraw          = true;
  uint8_t  currentPage          = PAGE_WEATHER;
  uint32_t page2EnteredMs       = 0;
  uint8_t  wifiFailCount        = 0;
  uint32_t lastDisplayReinitMs  = 0;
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

ButtonTracker btnKey  = { BTN_KEY_PIN };
ButtonTracker btnBoot = { BTN_BOOT_PIN };

char     g_mqttClientId[32] = {0};
uint32_t lastWifiAttemptMs  = 0;
uint32_t lastMqttAttemptMs  = 0;
uint8_t  lastOtaShownPct    = 255;

// ============================================================================
// 6. FUNZIONI DI TEMPO E VALIDAZIONE
// ============================================================================
bool isSystemTimeValid(struct tm* outTimeInfo = nullptr, time_t* outEpoch = nullptr) {
  time_t now = time(nullptr);
  if (now < 1735689600) return false;
  if (outEpoch) *outEpoch = now;
  if (outTimeInfo) localtime_r(&now, outTimeInfo);
  return true;
}

bool formatCurrentTimeStr(char* outBuf, size_t outLen) {
  struct tm ti;
  if (isSystemTimeValid(&ti)) {
    snprintf(outBuf, outLen, "%02d/%02d %02d:%02d",
             ti.tm_mday, ti.tm_mon + 1, ti.tm_hour, ti.tm_min);
    return true;
  }
  return false;
}

void captureWeatherTimestamp() {
  if (formatCurrentTimeStr(weather.lastUpdateTimestamp, sizeof(weather.lastUpdateTimestamp))) {
    sysState.waitingNtpSync = false;
  } else {
    snprintf(weather.lastUpdateTimestamp, sizeof(weather.lastUpdateTimestamp), "Agg. ricevuto");
    sysState.waitingNtpSync = true;
  }
}

void updateRainIntervalTitle(uint32_t nowMs) {
  time_t nowEpoch = 0;
  bool timeOk = isSystemTimeValid(nullptr, &nowEpoch);

  if (!weather.hasPrevRainRx) {
    snprintf(weather.rainCardTitle, sizeof(weather.rainCardTitle), "PIOGGIA");
  } else {
    uint32_t deltaSec = 0;
    if (timeOk && weather.prevRainEpoch > 0 && nowEpoch >= weather.prevRainEpoch) {
      deltaSec = (uint32_t)(nowEpoch - weather.prevRainEpoch);
    } else {
      deltaSec = (uint32_t)(nowMs - weather.prevRainRxMillis) / 1000UL;
    }

    uint32_t deltaMin = (deltaSec + 30UL) / 60UL;
    if (deltaSec < 30UL) {
      snprintf(weather.rainCardTitle, sizeof(weather.rainCardTitle), "PIOGGIA - <1min");
    } else if (deltaMin < 180UL) {
      snprintf(weather.rainCardTitle, sizeof(weather.rainCardTitle), "PIOGGIA - %lumin",
               (unsigned long)deltaMin);
    } else if (deltaMin < 1440UL) {
      snprintf(weather.rainCardTitle, sizeof(weather.rainCardTitle), "PIOGGIA - %luh%02lum",
               (unsigned long)(deltaMin / 60UL), (unsigned long)(deltaMin % 60UL));
    } else {
      snprintf(weather.rainCardTitle, sizeof(weather.rainCardTitle), "PIOGGIA - >24h");
    }
  }

  weather.hasPrevRainRx    = true;
  weather.prevRainRxMillis = nowMs;
  weather.prevRainEpoch    = timeOk ? nowEpoch : 0;
}

bool extractValidatedFloat(JsonVariantConst v, float minVal, float maxVal, float& destVal) {
  if (v.isNull()) return false;
  float parsed = NAN;

  if (v.is<float>() || v.is<int>() || v.is<double>()) {
    parsed = v.as<float>();
  } else if (v.is<const char*>()) {
    const char* s = v.as<const char*>();
    if (s == nullptr || *s == '\0') return false;
    char* endPtr = nullptr;
    parsed = strtof(s, &endPtr);
    if (endPtr == s || (*endPtr != '\0' && *endPtr != ' ')) return false;
  } else {
    return false;
  }

  if (isnan(parsed) || isinf(parsed) || parsed < minVal || parsed > maxVal) return false;
  destVal = parsed;
  return true;
}

bool extractStatusField(JsonVariantConst v, char* rawOut, size_t rawLen) {
  if (!v.is<const char*>()) {
    snprintf(rawOut, rawLen, "Mancante");
    return false;
  }
  const char* s = v.as<const char*>();
  if (s == nullptr || *s == '\0') {
    snprintf(rawOut, rawLen, "Vuoto");
    return false;
  }
  while (*s == ' ') s++;
  snprintf(rawOut, rawLen, "%s", s);
  return (strncasecmp(s, "ok", 2) == 0 && (s[2] == '\0' || s[2] == ' '));
}

bool evaluateTopRightStatus(char* outMsg, size_t outLen) {
  if (!sysState.wifiConnected) {
    snprintf(outMsg, outLen, "WiFi ESP assente");
    return true;
  }
  if (!sysState.mqttConnected) {
    snprintf(outMsg, outLen, "MQTT offline");
    return true;
  }
  if (!weather.hasEverReceived) {
    snprintf(outMsg, outLen, "Attesa stazione...");
    return false;
  }
  if (weather.isStale) {
    snprintf(outMsg, outLen, "Dati non aggiornati");
    return true;
  }

  if (stHealth.received) {
    if (!stHealth.ethOk && !stHealth.wifiOk) {
      snprintf(outMsg, outLen, "Err: Rete Stazione");
      return true;
    }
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

  if (weather.lastPacketHadAnomaly) {
    snprintf(outMsg, outLen, "Dato meteo anomalo");
    return true;
  }

  snprintf(outMsg, outLen, "E' tutto ok!");
  return false;
}

// ============================================================================
// 7. MODULO GRAFICO (INCLUSA SCHERMATA DI AVANZAMENTO OTA)
// ============================================================================

void initDisplayHardware() {
  if (RLCD_TE_PIN >= 0) pinMode(RLCD_TE_PIN, INPUT);
  SPI.begin(RLCD_SCK_PIN, -1, RLCD_MOSI_PIN, RLCD_CS_PIN);
  u8g2.setBusClock(20000000);
  u8g2.begin();
  u8g2.enableUTF8Print();
  sysState.lastDisplayReinitMs = millis();
}

void refreshDisplayRegisters() {
  Serial.println("[RLCD] Refresh preventivo registri ST7305...");
  u8g2.initDisplay();
  u8g2.setPowerSave(0);
  sysState.lastDisplayReinitMs = millis();
  sysState.needsRedraw = true;
}

void drawOtaProgressScreen(uint8_t percent, const char* statusText) {
  u8g2.clearBuffer();
  u8g2.setDrawColor(1);

  u8g2.drawFrame(12, 12, SCREEN_WIDTH - 24, SCREEN_HEIGHT - 24);
  u8g2.drawFrame(13, 13, SCREEN_WIDTH - 26, SCREEN_HEIGHT - 26);

  u8g2.setFont(u8g2_font_helvB14_tf);
  const char* title = "AGGIORNAMENTO OTA";
  int16_t tw = u8g2.getUTF8Width(title);
  u8g2.drawUTF8((SCREEN_WIDTH - tw) / 2, 62, title);

  u8g2.setFont(u8g2_font_helvB10_tf);
  int16_t sw = u8g2.getUTF8Width(statusText);
  u8g2.drawUTF8((SCREEN_WIDTH - sw) / 2, 102, statusText);

  // Barra di avanzamento
  const int16_t barX = 40;
  const int16_t barY = 135;
  const int16_t barW = SCREEN_WIDTH - 80;
  const int16_t barH = 34;

  u8g2.drawFrame(barX, barY, barW, barH);
  u8g2.drawFrame(barX + 1, barY + 1, barW - 2, barH - 2);

  if (percent > 100) percent = 100;
  int16_t fillW = ((barW - 8) * (int16_t)percent) / 100;
  if (fillW > 0) {
    u8g2.drawBox(barX + 4, barY + 4, fillW, barH - 8);
  }

  char pctBuf[16];
  snprintf(pctBuf, sizeof(pctBuf), "%u %%", (unsigned)percent);
  u8g2.setFont(u8g2_font_helvB18_tf);
  int16_t pw = u8g2.getUTF8Width(pctBuf);
  u8g2.drawUTF8((SCREEN_WIDTH - pw) / 2, 212, pctBuf);

  u8g2.setFont(u8g2_font_helvR08_tf);
  const char* warn = "Non scollegare l'alimentazione durante il riavvio";
  int16_t ww = u8g2.getUTF8Width(warn);
  u8g2.drawUTF8((SCREEN_WIDTH - ww) / 2, 255, warn);

  u8g2.sendBuffer();
}

void drawCommonHeader() {
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_helvB10_tf);

  char leftHeader[44];
  if (sysState.currentPage == PAGE_WEATHER) {
    if (weather.hasEverReceived) {
      snprintf(leftHeader, sizeof(leftHeader), "[1/2] Agg: %s", weather.lastUpdateTimestamp);
    } else {
      snprintf(leftHeader, sizeof(leftHeader), "[1/2] %s", weather.lastUpdateTimestamp);
    }
  } else {
    snprintf(leftHeader, sizeof(leftHeader), "[2/2] STATO STAZIONE");
  }
  u8g2.drawUTF8(6, 20, leftHeader);

  char statusMsg[32];
  bool isAlert = evaluateTopRightStatus(statusMsg, sizeof(statusMsg));

  int16_t statusW = u8g2.getUTF8Width(statusMsg);
  if (isAlert) {
    int16_t boxW = statusW + 14;
    int16_t boxX = SCREEN_WIDTH - 6 - boxW;
    u8g2.setDrawColor(1);
    u8g2.drawRBox(boxX, 4, boxW, 22, 3);
    u8g2.setDrawColor(0);
    u8g2.drawUTF8(boxX + 7, 20, statusMsg);
    u8g2.setDrawColor(1);
  } else {
    u8g2.setDrawColor(1);
    u8g2.drawUTF8(SCREEN_WIDTH - 8 - statusW, 20, statusMsg);
  }

  u8g2.drawHLine(0, 29, SCREEN_WIDTH);
  u8g2.drawHLine(0, 30, SCREEN_WIDTH);
}

void drawMetricBox(int16_t x, int16_t y, int16_t w, int16_t h, const char* title, const char* value) {
  u8g2.setDrawColor(1);
  u8g2.drawFrame(x, y, w, h);
  u8g2.drawFrame(x + 1, y + 1, w - 2, h - 2);

  const int16_t headerH = 22;
  u8g2.drawBox(x + 2, y + 2, w - 4, headerH);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_helvB10_tf);
  u8g2.drawUTF8(x + 7, y + 18, title);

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

void drawWeatherPage() {
  const int16_t centerTopY    = 38;
  const int16_t centerBottomY = 212;
  const int16_t centerH       = centerBottomY - centerTopY;

  const int16_t leftX = 8;
  const int16_t leftW = 200;

  u8g2.setDrawColor(1);
  u8g2.drawFrame(leftX, centerTopY, leftW, centerH);
  u8g2.drawFrame(leftX + 1, centerTopY + 1, leftW - 2, centerH - 2);

  u8g2.drawBox(leftX + 2, centerTopY + 2, leftW - 4, 22);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_helvB10_tf);
  u8g2.drawUTF8(leftX + 8, centerTopY + 18, "TEMPERATURA");
  u8g2.setDrawColor(1);

  char tempNum[16];
  if (weather.tempOk) {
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

  const int16_t rightX = 216;
  const int16_t rightW = 176;
  const int16_t gapY   = 8;
  const int16_t boxH1  = (centerH - gapY) / 2;
  const int16_t boxH2  = centerH - boxH1 - gapY;

  char humStr[24];
  char pressStr[24];
  snprintf(humStr,   sizeof(humStr),   weather.humOk   ? "%.1f %%"  : "--.- %%",   weather.humidity);
  snprintf(pressStr, sizeof(pressStr), weather.pressOk ? "%.1f hPa" : "----.- hPa", weather.pressure);

  drawMetricBox(rightX, centerTopY, rightW, boxH1, "UMIDITA'", humStr);
  drawMetricBox(rightX, centerTopY + boxH1 + gapY, rightW, boxH2, "PRESSIONE", pressStr);

  const int16_t footY = 220;
  const int16_t footH = 72;
  const int16_t gapX  = 8;
  const int16_t footW = (SCREEN_WIDTH - 16 - gapX) / 2;

  char rainStr[24];
  char rainDailyStr[24];
  snprintf(rainStr,      sizeof(rainStr),      weather.rainOk      ? "%.1f mm" : "-.- mm", weather.watermm);
  snprintf(rainDailyStr, sizeof(rainDailyStr), weather.rainDailyOk ? "%.1f mm" : "-.- mm", weather.watermmdaily);

  drawMetricBox(8, footY, footW, footH, weather.rainCardTitle, rainStr);
  drawMetricBox(8 + footW + gapX, footY, footW, footH, "PIOGGIA 24H", rainDailyStr);
}

void drawDiagModuleCard(int16_t x, int16_t y, int16_t w, int16_t h,
                        const char* moduleTitle, const char* subDesc,
                        const char* badgeText, uint8_t stateMode) {
  u8g2.setDrawColor(1);
  u8g2.drawFrame(x, y, w, h);
  u8g2.drawFrame(x + 1, y + 1, w - 2, h - 2);

  u8g2.setFont(u8g2_font_helvB10_tf);
  u8g2.drawUTF8(x + 10, y + 21, moduleTitle);

  u8g2.setFont(u8g2_font_helvR08_tf);
  u8g2.drawUTF8(x + 10, y + 38, subDesc);

  u8g2.setFont(u8g2_font_helvB10_tf);
  int16_t bw = u8g2.getUTF8Width(badgeText) + 16;
  if (bw < 52) bw = 52;
  int16_t bx = x + w - bw - 8;
  int16_t by = y + (h - 24) / 2;

  if (stateMode == 3) {
    u8g2.setDrawColor(1);
    u8g2.drawRBox(bx, by, bw, 24, 3);
    u8g2.setDrawColor(0);
    int16_t tw = u8g2.getUTF8Width(badgeText);
    u8g2.drawUTF8(bx + (bw - tw) / 2, by + 17, badgeText);
    u8g2.setDrawColor(1);
  } else {
    u8g2.setDrawColor(1);
    u8g2.drawRFrame(bx, by, bw, 24, 3);
    if (stateMode != 2) {
      u8g2.drawRFrame(bx + 1, by + 1, bw - 2, 22, 2);
    }
    int16_t tw = u8g2.getUTF8Width(badgeText);
    u8g2.drawUTF8(bx + (bw - tw) / 2, by + 17, badgeText);
  }
}

void drawDiagnosticsPage() {
  const int16_t colW   = 188;
  const int16_t cardH  = 50;
  const int16_t gapX   = 8;
  const int16_t gapY   = 8;
  const int16_t startX = 8;
  const int16_t startY = 38;

  bool netRedundantOk = (stHealth.ethOk || stHealth.wifiOk);

  uint8_t shtMode   = !stHealth.received ? 0 : (stHealth.shtOk   ? 1 : 3);
  uint8_t bmpMode   = !stHealth.received ? 0 : (stHealth.bmpOk   ? 1 : 3);
  uint8_t rtcMode   = !stHealth.received ? 0 : (stHealth.rtcOk   ? 1 : 3);
  uint8_t blynkMode = !stHealth.received ? 0 : (stHealth.blynkOk ? 1 : 3);
  uint8_t ethMode   = !stHealth.received ? 0 : (stHealth.ethOk   ? 1 : (netRedundantOk ? 2 : 3));
  uint8_t wifiMode  = !stHealth.received ? 0 : (stHealth.wifiOk  ? 1 : (netRedundantOk ? 2 : 3));

  const char* shtBadge   = !stHealth.received ? "--" : (stHealth.shtOk   ? "OK" : "ERR");
  const char* bmpBadge   = !stHealth.received ? "--" : (stHealth.bmpOk   ? "OK" : "ERR");
  const char* rtcBadge   = !stHealth.received ? "--" : (stHealth.rtcOk   ? "OK" : "ERR");
  const char* blynkBadge = !stHealth.received ? "--" : (stHealth.blynkOk ? "OK" : "ERR");
  const char* ethBadge   = !stHealth.received ? "--" : (stHealth.ethOk   ? "OK" : (netRedundantOk ? "STBY" : "ERR"));
  const char* wifiBadge  = !stHealth.received ? "--" : (stHealth.wifiOk  ? "OK" : (netRedundantOk ? "STBY" : "ERR"));

  drawDiagModuleCard(startX, startY, colW, cardH,
                     "SENSORE SHT", "Temp / Umidita'", shtBadge, shtMode);
  drawDiagModuleCard(startX + colW + gapX, startY, colW, cardH,
                     "SENSORE BMP", "Pressione Atm.", bmpBadge, bmpMode);

  const char* wifiSub = (!stHealth.wifiOk && stHealth.ethOk && stHealth.received)
                        ? "In errore (Usa ETH)" : "Rete Wireless Staz.";
  const char* ethSub  = (!stHealth.ethOk && stHealth.wifiOk && stHealth.received)
                        ? "In errore (Usa WiFi)" : "Rete Cablata LAN";

  drawDiagModuleCard(startX, startY + (cardH + gapY), colW, cardH,
                     "ETHERNET", ethSub, ethBadge, ethMode);
  drawDiagModuleCard(startX + colW + gapX, startY + (cardH + gapY), colW, cardH,
                     "WI-FI STAZ.", wifiSub, wifiBadge, wifiMode);

  drawDiagModuleCard(startX, startY + 2 * (cardH + gapY), colW, cardH,
                     "MODULO RTC", "Orologio Hardware", rtcBadge, rtcMode);
  drawDiagModuleCard(startX + colW + gapX, startY + 2 * (cardH + gapY), colW, cardH,
                     "CLOUD BLYNK", "Telemetria Remota", blynkBadge, blynkMode);

  const int16_t footY = 214;
  const int16_t footH = 78;
  const int16_t footW = SCREEN_WIDTH - 16;

  u8g2.setDrawColor(1);
  u8g2.drawFrame(8, footY, footW, footH);
  u8g2.drawFrame(9, footY + 1, footW - 2, footH - 2);

  u8g2.drawBox(10, footY + 2, footW - 4, 20);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_helvB08_tf);

  char diagHeader[68];
  snprintf(diagHeader, sizeof(diagHeader), "DIAGNOSTICA ESP32 (%s.local) | Diag: %s",
           OTA_HOSTNAME, stHealth.lastDiagTimestamp);
  u8g2.drawUTF8(16, footY + 16, diagHeader);
  u8g2.setDrawColor(1);

  char espLine1[76];
  if (sysState.wifiConnected) {
    IPAddress ip = WiFi.localIP();
    snprintf(espLine1, sizeof(espLine1), "IP: %u.%u.%u.%u (%ld dBm) | MQTT: %s",
             ip[0], ip[1], ip[2], ip[3], (long)WiFi.RSSI(),
             sysState.mqttConnected ? "OK" : "OFFLINE");
  } else {
    snprintf(espLine1, sizeof(espLine1), "WiFi ESP: DISCONNESSO | MQTT: OFFLINE");
  }
  u8g2.setFont(u8g2_font_helvB08_tf);
  u8g2.drawUTF8(16, footY + 42, espLine1);

  uint32_t remSec = 0;
  uint32_t elapsedP2 = (uint32_t)(millis() - sysState.page2EnteredMs);
  if (elapsedP2 < PAGE2_AUTO_RETURN_MS) {
    remSec = (PAGE2_AUTO_RETURN_MS - elapsedP2 + 999UL) / 1000UL;
  }

  uint32_t upSec  = millis() / 1000UL;
  uint32_t upDays = upSec / 86400UL;
  uint32_t upHrs  = (upSec % 86400UL) / 3600UL;
  uint32_t upMin  = (upSec % 3600UL) / 60UL;
  uint32_t freeKb = ESP.getFreeHeap() / 1024UL;

  char espLine2[82];
  snprintf(espLine2, sizeof(espLine2), "Up: %lug %02luh %02lum | RAM: %luKB | Auto-esc: %lus",
           (unsigned long)upDays, (unsigned long)upHrs, (unsigned long)upMin,
           (unsigned long)freeKb, (unsigned long)remSec);
  u8g2.setFont(u8g2_font_helvR08_tf);
  u8g2.drawUTF8(16, footY + 64, espLine2);
}

void renderScreen() {
  if (sysState.otaInProgress) return;
  u8g2.clearBuffer();
  drawCommonHeader();

  if (sysState.currentPage == PAGE_WEATHER) {
    drawWeatherPage();
  } else {
    drawDiagnosticsPage();
  }

  u8g2.sendBuffer();
}

// ============================================================================
// 8. PARSING MQTT PROTETTO
// ============================================================================
void processWeatherPayload(const byte* payload, unsigned int length) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload, length);

  if (err || !doc.is<JsonObjectConst>()) {
    weather.lastPacketHadAnomaly = true;
    sysState.needsRedraw = true;
    return;
  }

  JsonObjectConst root = doc.as<JsonObjectConst>();
  float val = 0.0f;
  bool anyValid   = false;
  bool anyInvalid = false;

  if (extractValidatedFloat(root["temperature"], MIN_TEMP_C, MAX_TEMP_C, val)) {
    weather.temperature = val; weather.tempOk = true; anyValid = true;
  } else { weather.tempOk = false; anyInvalid = true; }

  if (extractValidatedFloat(root["humidity"], MIN_HUM_PCT, MAX_HUM_PCT, val)) {
    weather.humidity = val; weather.humOk = true; anyValid = true;
  } else { weather.humOk = false; anyInvalid = true; }

  if (extractValidatedFloat(root["dewpoint"], MIN_DEW_C, MAX_DEW_C, val)) {
    weather.dewpoint = val; weather.dewOk = true; anyValid = true;
  } else { weather.dewOk = false; anyInvalid = true; }

  if (extractValidatedFloat(root["pressure"], MIN_PRESS_HPA, MAX_PRESS_HPA, val)) {
    weather.pressure = val; weather.pressOk = true; anyValid = true;
  } else { weather.pressOk = false; anyInvalid = true; }

  bool currentRainValid = false;
  if (extractValidatedFloat(root["watermm"], MIN_RAIN_MM, MAX_RAIN_MM, val)) {
    weather.watermm = val; weather.rainOk = true; currentRainValid = true; anyValid = true;
  } else { weather.rainOk = false; anyInvalid = true; }

  if (extractValidatedFloat(root["watermmdaily"], MIN_RAIN_MM, MAX_RAIN_MM, val)) {
    weather.watermmdaily = val; weather.rainDailyOk = true; anyValid = true;
  } else { weather.rainDailyOk = false; anyInvalid = true; }

  uint32_t nowMs = millis();
  if (currentRainValid) {
    updateRainIntervalTitle(nowMs);
  }

  if (anyValid) {
    weather.hasEverReceived = true;
    weather.isStale         = false;
    weather.lastRxMillis    = nowMs;
    captureWeatherTimestamp();
  }

  weather.lastPacketHadAnomaly = anyInvalid;
  sysState.needsRedraw         = true;
}

void processStationErrorPayload(const byte* payload, unsigned int length) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload, length);
  StationHealth prev = stHealth;

  if (err || !doc.is<JsonObjectConst>()) {
    stHealth.received   = true;
    stHealth.parseError = true;
  } else {
    JsonObjectConst root = doc.as<JsonObjectConst>();
    stHealth.received    = true;
    stHealth.parseError  = false;

    stHealth.shtOk   = extractStatusField(root["shtstatus"],   stHealth.shtRaw,   sizeof(stHealth.shtRaw));
    stHealth.bmpOk   = extractStatusField(root["bmpstatus"],   stHealth.bmpRaw,   sizeof(stHealth.bmpRaw));
    stHealth.rtcOk   = extractStatusField(root["rtcstatus"],   stHealth.rtcRaw,   sizeof(stHealth.rtcRaw));
    stHealth.ethOk   = extractStatusField(root["ethstatus"],   stHealth.ethRaw,   sizeof(stHealth.ethRaw));
    stHealth.wifiOk  = extractStatusField(root["wifistatus"],  stHealth.wifiRaw,  sizeof(stHealth.wifiRaw));
    stHealth.blynkOk = extractStatusField(root["blynkstatus"], stHealth.blynkRaw, sizeof(stHealth.blynkRaw));

    if (!formatCurrentTimeStr(stHealth.lastDiagTimestamp, sizeof(stHealth.lastDiagTimestamp))) {
      snprintf(stHealth.lastDiagTimestamp, sizeof(stHealth.lastDiagTimestamp), "Ricevuto");
    }
  }

  bool stateChanged = (prev.received   != stHealth.received)   ||
                      (prev.parseError != stHealth.parseError) ||
                      (prev.shtOk      != stHealth.shtOk)      ||
                      (prev.bmpOk      != stHealth.bmpOk)      ||
                      (prev.rtcOk      != stHealth.rtcOk)      ||
                      (prev.ethOk      != stHealth.ethOk)      ||
                      (prev.wifiOk     != stHealth.wifiOk)     ||
                      (prev.blynkOk    != stHealth.blynkOk);

  if (stateChanged || sysState.currentPage == PAGE_DIAGNOSTICS) {
    sysState.needsRedraw = true;
  }
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  if (topic == nullptr || payload == nullptr || length == 0 || length > 1024) return;
  if (strcmp(topic, MQTT_WEATHER_TOPIC) == 0) {
    processWeatherPayload(payload, length);
  } else if (strcmp(topic, MQTT_ERROR_TOPIC) == 0) {
    processStationErrorPayload(payload, length);
  }
}

// ============================================================================
// 9. GESTIONE PULSANTI & RITORNO AUTOMATICO A PAGINA 1 (60s)
// ============================================================================
void switchToPage(uint8_t nextPage) {
  if (sysState.currentPage == nextPage) return;
  sysState.currentPage = nextPage;
  if (sysState.currentPage == PAGE_DIAGNOSTICS) {
    sysState.page2EnteredMs = millis();
  }
  sysState.needsRedraw = true;
}

void pollButton(ButtonTracker& btn) {
  bool raw = digitalRead(btn.pin);
  uint32_t now = millis();

  if (raw != btn.lastRawState) {
    btn.lastDebounceMs = now;
    btn.lastRawState   = raw;
  }

  if ((uint32_t)(now - btn.lastDebounceMs) >= 45UL) {
    if (raw != btn.stableState) {
      btn.stableState = raw;
      if (btn.stableState == LOW) {
        btn.pressStartMs   = now;
        btn.longPressFired = false;
      } else if (!btn.longPressFired) {
        uint8_t nextP = (sysState.currentPage + 1) % PAGE_COUNT;
        switchToPage(nextP);
      }
    } else if (btn.stableState == LOW && !btn.longPressFired) {
      if ((uint32_t)(now - btn.pressStartMs) >= 2000UL) {
        btn.longPressFired = true;
        refreshDisplayRegisters();
      }
    }
  }
}

void handlePage2AutoReturn() {
  if (sysState.currentPage != PAGE_DIAGNOSTICS) return;
  if ((uint32_t)(millis() - sysState.page2EnteredMs) >= PAGE2_AUTO_RETURN_MS) {
    Serial.println("[UI] 60s trascorsi su Pagina 2 -> ritorno automatico a Pagina 1.");
    switchToPage(PAGE_WEATHER);
  }
}

// ============================================================================
// 10. ARDUINO OTA LOCALE SICURO + RETE + WATCHDOG
// ============================================================================
void initArduinoOTA() {
  if (sysState.otaInitialized) return;

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  if (OTA_PASSWORD[0] != '\0') {
    ArduinoOTA.setPassword(OTA_PASSWORD);
  }

  ArduinoOTA.onStart([]() {
    sysState.otaInProgress = true;
    lastOtaShownPct = 255;
    esp_task_wdt_reset();
    Serial.println("[OTA] Avvio aggiornamento firmware...");
    drawOtaProgressScreen(0, "Ricezione pacchetto...");
  });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    esp_task_wdt_reset();
    if (total == 0) return;
    uint8_t pct = (uint8_t)((progress * 100ULL) / total);
    // Aggiorna il display solo ogni 5% per non rallentare il trasferimento TCP
    if (pct >= lastOtaShownPct + 5 || pct == 100) {
      lastOtaShownPct = pct;
      drawOtaProgressScreen(pct, "Scrittura in Flash...");
    }
  });

  ArduinoOTA.onEnd([]() {
    esp_task_wdt_reset();
    Serial.println("\n[OTA] Completato! Riavvio in corso...");
    drawOtaProgressScreen(100, "Completato! Riavvio...");
  });

  ArduinoOTA.onError([](ota_error_t error) {
    sysState.otaInProgress = false;
    sysState.needsRedraw   = true;
    Serial.printf("[OTA] Errore (%u)!\n", (unsigned)error);
    drawOtaProgressScreen(0, "Errore OTA! Ripristino...");
    delay(1500);
  });

  ArduinoOTA.begin();
  sysState.otaInitialized = true;
  Serial.printf("[OTA] In ascolto su %s.local\n", OTA_HOSTNAME);
}

void handleWiFiAndNtp() {
  bool connectedNow = (WiFi.status() == WL_CONNECTED);

  if (connectedNow != sysState.wifiConnected) {
    sysState.wifiConnected = connectedNow;
    sysState.needsRedraw   = true;

    if (connectedNow) {
      sysState.wifiFailCount = 0;
      IPAddress ip = WiFi.localIP();
      Serial.printf("[WIFI] Connesso! IP: %u.%u.%u.%u\n", ip[0], ip[1], ip[2], ip[3]);

      if (!sysState.ntpConfigured) {
        configTzTime(NTP_TIMEZONE, NTP_SERVER_1, NTP_SERVER_2);
        sysState.ntpConfigured = true;
      }
      initArduinoOTA();
    } else {
      Serial.println("[WIFI] Disconnesso!");
      sysState.mqttConnected = false;
    }
  }

  if (sysState.wifiConnected && sysState.otaInitialized) {
    ArduinoOTA.handle();
  }

  if (sysState.waitingNtpSync && isSystemTimeValid()) {
    captureWeatherTimestamp();
    sysState.needsRedraw = true;
  }

  if (!connectedNow) {
    uint32_t now = millis();
    if ((uint32_t)(now - lastWifiAttemptMs) >= WIFI_RETRY_INTERVAL_MS) {
      lastWifiAttemptMs = now;
      sysState.wifiFailCount++;

      if (sysState.wifiFailCount >= WIFI_MAX_FAILS_BEFORE_RESET) {
        Serial.println("[WIFI] Hard-reset radio Wi-Fi...");
        sysState.wifiFailCount = 0;
        WiFi.disconnect(true, true);
        WiFi.mode(WIFI_OFF);
        delay(50);
        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(false);
        WiFi.setSleep(false);
      } else {
        WiFi.disconnect();
      }

      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }
}

void handleMqtt() {
  if (!sysState.wifiConnected) return;

  bool connectedNow = mqttClient.connected();
  if (connectedNow != sysState.mqttConnected) {
    sysState.mqttConnected = connectedNow;
    sysState.needsRedraw   = true;
  }

  if (connectedNow) {
    mqttClient.loop();
    return;
  }

  uint32_t now = millis();
  if ((uint32_t)(now - lastMqttAttemptMs) >= MQTT_RETRY_INTERVAL_MS) {
    lastMqttAttemptMs = now;
    bool ok = (MQTT_USER[0] != '\0')
              ? mqttClient.connect(g_mqttClientId, MQTT_USER, MQTT_PASS)
              : mqttClient.connect(g_mqttClientId);

    if (ok) {
      mqttClient.subscribe(MQTT_WEATHER_TOPIC);
      mqttClient.subscribe(MQTT_ERROR_TOPIC);
      sysState.mqttConnected = true;
      sysState.needsRedraw   = true;
    }
  }
}

void handleMaintenanceAndWatchdogs() {
  uint32_t now = millis();

  if (weather.hasEverReceived && !weather.isStale) {
    if ((uint32_t)(now - weather.lastRxMillis) >= STALE_DATA_TIMEOUT_MS) {
      weather.isStale      = true;
      sysState.needsRedraw = true;
    }
  }

  if (!sysState.otaInProgress &&
      (uint32_t)(now - sysState.lastDisplayReinitMs) >= DISPLAY_REINIT_INTERVAL_MS) {
    refreshDisplayRegisters();
  }
}

// ============================================================================
// 11. SETUP & LOOP PRINCIPALE
// ============================================================================
void initHardwareWatchdog() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wdtConfig = {
    .timeout_ms     = WDT_TIMEOUT_SECONDS * 1000,
    .idle_core_mask = 0,
    .trigger_panic  = true
  };
  if (esp_task_wdt_reconfigure(&wdtConfig) != ESP_OK) {
    esp_task_wdt_init(&wdtConfig);
  }
#else
  esp_task_wdt_init(WDT_TIMEOUT_SECONDS, true);
#endif
  if (esp_task_wdt_status(NULL) != ESP_OK) {
    esp_task_wdt_add(NULL);
  }
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (uint32_t)(millis() - t0) < 1200UL) {
    yield();
  }

  pinMode(BTN_KEY_PIN,  INPUT_PULLUP);
  pinMode(BTN_BOOT_PIN, INPUT_PULLUP);

  uint32_t macLow = (uint32_t)(ESP.getEfuseMac() & 0xFFFFFFFFULL);
  snprintf(g_mqttClientId, sizeof(g_mqttClientId), "%s_%08lX",
           MQTT_CLIENT_PREFIX, (unsigned long)macLow);

  initDisplayHardware();
  renderScreen();
  sysState.needsRedraw = false;

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  lastWifiAttemptMs = millis();

  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setKeepAlive(60);
  mqttClient.setSocketTimeout(3);
  mqttClient.setBufferSize(1024);
  mqttClient.setCallback(onMqttMessage);

  initHardwareWatchdog();
}

void loop() {
  esp_task_wdt_reset();

  pollButton(btnKey);
  pollButton(btnBoot);
  handlePage2AutoReturn();

  handleWiFiAndNtp();
  handleMqtt();
  handleMaintenanceAndWatchdogs();

  if (sysState.needsRedraw && !sysState.otaInProgress) {
    sysState.needsRedraw = false;
    renderScreen();
  }

  delay(5);
}