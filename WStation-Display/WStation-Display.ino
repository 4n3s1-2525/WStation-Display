/**
 * @file WStation-Display.ino
 * @brief Firmware High-Reliability 24/7 per Waveshare ESP32-S3-RLCD-4.2
 * @details
 *  - 3 pagine: Meteo, Stato moduli stazione (10 sottosistemi), Dettagli sistema stazione/display
 *  - Auto-ritorno automatico a Pagina 1 (Meteo) dopo 60s di permanenza sulle pagine diagnostiche
 *  - Compatibile sia con il report diagnostico esteso (WStation >= 0.5.0) sia con quello storico
 *  - Aggiornamento firmware locale via Wi-Fi con ArduinoOTA (password + mDNS)
 *  - Pagina OTA a schermo intero: percentuale, barra, KB ricevuti, velocita', tempo ed esito
 *  - Zero allocazioni dinamiche String, Hardware WDT sicuro, Auto-Recovery Wi-Fi
 *  - Risparmio energetico: CPU a frequenza ridotta, Wi-Fi modem sleep, RLCD in Low Power Mode
 *    (sospesi automaticamente durante un aggiornamento OTA)
 */

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Update.h>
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
// Credenziali Wi-Fi, MQTT e OTA: copiare secrets.example.h in secrets.h (ignorato da git)
// e inserire i propri valori. Senza secrets.h si compila con i segnaposto dell'esempio.
#if __has_include("secrets.h")
  #include "secrets.h"
#else
  #warning "secrets.h non trovato: uso i segnaposto di secrets.example.h"
  #include "secrets.example.h"
#endif

const char* WIFI_SSID          = SECRET_WIFI_SSID;
const char* WIFI_PASS          = SECRET_WIFI_PASS;

const char* MQTT_SERVER        = SECRET_MQTT_SERVER;
const uint16_t MQTT_PORT       = SECRET_MQTT_PORT;
const char* MQTT_USER          = SECRET_MQTT_USER;      // "" se non usato
const char* MQTT_PASS          = SECRET_MQTT_PASS;      // "" se non usato
const char* MQTT_CLIENT_PREFIX = "ESP32S3_RLCD";

// Configurazione OTA Locale (Arduino IDE -> Strumenti -> Porta -> wdisplay-rlcd.local)
const char* OTA_HOSTNAME       = "wdisplay-rlcd";
const char* OTA_PASSWORD       = SECRET_OTA_PASSWORD;   // "" = OTA senza password (sconsigliato)

// Topic MQTT sottoscritti
const char* MQTT_WEATHER_TOPIC = "wstation/data";
const char* MQTT_ERROR_TOPIC   = "wstation/error";

// Fuso orario Italia (CET/CEST automatico)
const char* NTP_TIMEZONE       = "CET-1CEST,M3.5.0/2,M10.5.0/3";
const char* NTP_SERVER_1       = "pool.ntp.org";
const char* NTP_SERVER_2       = "time.inrim.it";

// Tempistiche (aritmetica unsigned anti-overflow 49.7 giorni)
const uint32_t PAGE2_AUTO_RETURN_MS        = 60UL * 1000UL;       // Ritorno a Pagina 1 dopo 60s (pagine 2 e 3)
const uint32_t WIFI_RETRY_INTERVAL_MS      = 10000UL;
const uint32_t MQTT_RETRY_INTERVAL_MS      = 5000UL;
const uint32_t STALE_DATA_TIMEOUT_MS       = 35UL * 60UL * 1000UL;
const uint32_t DISPLAY_REINIT_INTERVAL_MS  = 24UL * 3600UL * 1000UL;
const uint8_t  WIFI_MAX_FAILS_BEFORE_RESET = 18;
const uint32_t WDT_TIMEOUT_SECONDS         = 15;
const uint16_t MQTT_MAX_PAYLOAD            = 2048;                // Report diagnostico esteso ~1 KB

// ----------------------------------------------------------------------------
// Risparmio energetico (l'RLCD e' riflettivo: non ha retroilluminazione ne' touch)
// ----------------------------------------------------------------------------
// Frequenza CPU in MHz: 80 / 160 / 240 (240 = default ESP32-S3, nessun risparmio).
// 80 MHz e' il minimo che mantiene attivo il Wi-Fi ed e' ampiamente sufficiente.
#define POWER_CPU_FREQ_MHZ        80
// 1 = Wi-Fi in modem sleep (la radio dorme tra i beacon dell'access point),
// 0 = radio sempre accesa (comportamento precedente). Disattivato durante l'OTA.
#define POWER_WIFI_MODEM_SLEEP    1
// 1 = controller ST7305 in Low Power Mode (refresh del pannello a 1 Hz invece di 32 Hz),
// 0 = High Power Mode (comportamento precedente). Durante l'OTA si torna in High Power Mode.
// Un cambio pagina puo' comparire con fino a ~1 s di ritardo.
#define POWER_LCD_LOW_POWER_MODE  1
// Pausa a fine loop() in ms (prima 5): meno cicli a vuoto, pulsanti ancora reattivi (< 45 ms)
#define POWER_LOOP_DELAY_MS       20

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
  PAGE_DETAILS     = 2,
  PAGE_COUNT       = 3
};

// Stato di un sottosistema della stazione (vocabolario: Ok / Avviso / Errore / Standby / Off / N/D)
enum ModStatus : uint8_t {
  MS_UNKNOWN = 0,
  MS_OK,
  MS_STANDBY,
  MS_OFF,
  MS_WARN,
  MS_ERR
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
  bool extended                 = false;   // Report esteso (firmware stazione >= 0.5.0)
  bool isStale                  = false;   // Nessun report recente dalla stazione
  uint32_t lastRxMillis         = 0;

  // Stato dei sottosistemi
  ModStatus sht                 = MS_UNKNOWN;
  ModStatus bmp                 = MS_UNKNOWN;
  ModStatus rtc                 = MS_UNKNOWN;
  ModStatus rtcBattery          = MS_UNKNOWN;
  ModStatus eth                 = MS_UNKNOWN;
  ModStatus wifi                = MS_UNKNOWN;
  ModStatus ntp                 = MS_UNKNOWN;
  ModStatus blynk               = MS_UNKNOWN;
  ModStatus pws                 = MS_UNKNOWN;
  ModStatus rain                = MS_UNKNOWN;
  ModStatus report              = MS_UNKNOWN;

  // Dettagli (valori negativi / vuoti = non disponibili)
  int16_t  shtSamples           = -1;
  int16_t  bmpSamples           = -1;
  float    rtcTemp              = NAN;
  int32_t  rainSpikes           = -1;
  int16_t  ethSpeed             = -1;
  int16_t  wifiRssi             = 0;      // 0 = non disponibile
  int16_t  pwsCode              = 0;
  int32_t  missedReports        = -1;
  int32_t  safetyResets         = -1;
  int32_t  cycles               = -1;
  int32_t  awakeMs              = -1;
  int32_t  freeHeap             = -1;
  int16_t  intervalMin          = 0;
  uint32_t stationEpoch         = 0;      // "ts" (UTC) del report, 0 se assente

  char netIf[8]                 = "--";
  char ip[16]                   = "";
  char ntpSync[12]              = "";
  char fw[12]                   = "--";
  char resetReason[14]          = "--";
  char wakeCause[10]            = "--";
  char stationTime[20]          = "";

  // Riepilogo calcolato localmente
  uint8_t errorCount            = 0;
  uint8_t warnCount             = 0;
  char errorList[64]            = "";
  char warnList[64]             = "";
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
// Stato della pagina OTA a schermo intero (vedi drawOtaScreen)
enum OtaPhase : uint8_t {
  OTA_PHASE_IDLE = 0,
  OTA_PHASE_RUNNING,
  OTA_PHASE_DONE,
  OTA_PHASE_ERROR
};

struct OtaUiState {
  uint8_t  phase          = OTA_PHASE_IDLE;
  bool     isFirmware     = true;    // false = immagine del file system
  uint8_t  percent        = 0;
  uint32_t progressBytes  = 0;
  uint32_t totalBytes     = 0;
  uint32_t startMs        = 0;
  uint32_t lastDrawMs     = 0;
  uint32_t resultSinceMs  = 0;       // Momento in cui e' comparso l'esito (errore)
  int16_t  lastDrawnPct   = -1;
  char     errorText[40]  = "";
};

OtaUiState otaUi;
const uint32_t OTA_DRAW_MIN_INTERVAL_MS = 300UL;          // Limita i refresh durante il trasferimento
const uint32_t OTA_ERROR_SCREEN_MS      = 10UL * 1000UL;  // Permanenza della schermata di errore

// Moduli mostrati nella pagina 2 (ordine di visualizzazione e nomi brevi per l'header)
enum StationModule : uint8_t {
  MOD_SHT = 0, MOD_BMP, MOD_RTC, MOD_ETH, MOD_WIFI,
  MOD_NTP, MOD_BLYNK, MOD_PWS, MOD_RAIN, MOD_REPORT,
  MOD_COUNT
};
const char* const MODULE_SHORT_NAMES[MOD_COUNT] = {
  "SHT", "BMP", "RTC", "ETH", "WIFI", "NTP", "BLYNK", "PWS", "PLUV", "REPORT"
};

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

// Converte una stringa di stato della stazione nel relativo enum (case-insensitive)
ModStatus parseStatusString(const char* s) {
  if (s == nullptr) return MS_UNKNOWN;
  while (*s == ' ') s++;
  if (*s == '\0') return MS_UNKNOWN;

  char buf[16];
  size_t n = 0;
  while (s[n] != '\0' && s[n] != ' ' && n < sizeof(buf) - 1) {
    buf[n] = (char)tolower((unsigned char)s[n]);
    n++;
  }
  buf[n] = '\0';

  if (strcmp(buf, "ok") == 0)                                                  return MS_OK;
  if (strcmp(buf, "errore") == 0 || strcmp(buf, "error") == 0 ||
      strcmp(buf, "err") == 0    || strcmp(buf, "ko") == 0)                     return MS_ERR;
  if (strcmp(buf, "avviso") == 0 || strcmp(buf, "warning") == 0 ||
      strcmp(buf, "warn") == 0)                                                return MS_WARN;
  if (strcmp(buf, "standby") == 0 || strcmp(buf, "stby") == 0)                 return MS_STANDBY;
  if (strcmp(buf, "off") == 0 || strcmp(buf, "disabilitato") == 0 ||
      strcmp(buf, "disabled") == 0)                                            return MS_OFF;
  if (strcmp(buf, "n/d") == 0 || strcmp(buf, "na") == 0 ||
      strcmp(buf, "n/a") == 0 || strcmp(buf, "--") == 0)                        return MS_UNKNOWN;
  return MS_WARN;  // Valore non riconosciuto: segnalato senza bloccare la UI
}

// Chiavi storiche: un campo mancante e' considerato errore (comportamento originale).
// Chiavi nuove: un campo mancante e' "non disponibile" (stazione con firmware precedente).
ModStatus extractStatus(JsonVariantConst v, bool missingIsError) {
  if (!v.is<const char*>()) return missingIsError ? MS_ERR : MS_UNKNOWN;
  ModStatus st = parseStatusString(v.as<const char*>());
  if (st == MS_UNKNOWN && missingIsError) {
    const char* raw = v.as<const char*>();
    if (raw == nullptr || *raw == '\0') return MS_ERR;
  }
  return st;
}

int32_t extractInt(JsonVariantConst v, int32_t fallback) {
  if (v.is<int>() || v.is<long>() || v.is<unsigned int>() || v.is<unsigned long>()) {
    return v.as<int32_t>();
  }
  if (v.is<float>() || v.is<double>()) {
    float f = v.as<float>();
    if (!isnan(f) && !isinf(f)) return (int32_t)lroundf(f);
  }
  return fallback;
}

void extractText(JsonVariantConst v, char* out, size_t outLen, const char* fallback) {
  const char* s = v.is<const char*>() ? v.as<const char*>() : nullptr;
  snprintf(out, outLen, "%s", (s != nullptr && *s != '\0') ? s : fallback);
}

ModStatus worstStatus(ModStatus a, ModStatus b) {
  return (a > b) ? a : b;  // L'ordine dell'enum va da "migliore" a "peggiore"
}

ModStatus getModuleStatus(uint8_t mod) {
  switch (mod) {
    case MOD_SHT:    return stHealth.sht;
    case MOD_BMP:    return stHealth.bmp;
    case MOD_RTC:    return worstStatus(stHealth.rtc, stHealth.rtcBattery == MS_WARN ? MS_WARN : MS_UNKNOWN);
    case MOD_ETH:    return stHealth.eth;
    case MOD_WIFI:   return stHealth.wifi;
    case MOD_NTP:    return stHealth.ntp;
    case MOD_BLYNK:  return stHealth.blynk;
    case MOD_PWS:    return stHealth.pws;
    case MOD_RAIN:   return stHealth.rain;
    case MOD_REPORT: return stHealth.isStale ? MS_ERR : stHealth.report;
    default:         return MS_UNKNOWN;
  }
}

// Ricalcola elenco errori/avvisi a partire dagli stati dei singoli moduli
void recomputeHealthSummary() {
  stHealth.errorCount = 0;
  stHealth.warnCount  = 0;
  stHealth.errorList[0] = '\0';
  stHealth.warnList[0]  = '\0';

  for (uint8_t m = 0; m < MOD_COUNT; m++) {
    ModStatus st = getModuleStatus(m);
    char* list = nullptr;
    size_t len = 0;
    if (st == MS_ERR) {
      stHealth.errorCount++;
      list = stHealth.errorList; len = sizeof(stHealth.errorList);
    } else if (st == MS_WARN) {
      stHealth.warnCount++;
      list = stHealth.warnList; len = sizeof(stHealth.warnList);
    } else {
      continue;
    }
    size_t used = strlen(list);
    if (used + strlen(MODULE_SHORT_NAMES[m]) + 3 >= len) continue;
    if (used > 0) strncat(list, ", ", len - used - 1);
    strncat(list, MODULE_SHORT_NAMES[m], len - strlen(list) - 1);
  }
}

// Mostra al massimo due nomi e poi "+N" per non uscire dall'header
void formatModuleSummary(const char* prefix, ModStatus wanted, uint8_t total, char* outMsg, size_t outLen) {
  snprintf(outMsg, outLen, "%s", prefix);
  uint8_t shown = 0;
  for (uint8_t m = 0; m < MOD_COUNT && shown < 2; m++) {
    if (getModuleStatus(m) != wanted) continue;
    strncat(outMsg, " ", outLen - strlen(outMsg) - 1);
    strncat(outMsg, MODULE_SHORT_NAMES[m], outLen - strlen(outMsg) - 1);
    shown++;
  }
  if (total > shown) {
    char extra[8];
    snprintf(extra, sizeof(extra), " +%u", (unsigned)(total - shown));
    strncat(outMsg, extra, outLen - strlen(outMsg) - 1);
  }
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
    if (stHealth.parseError) {
      snprintf(outMsg, outLen, "Err: Diag Stazione");
      return true;
    }
    if (stHealth.eth == MS_ERR && (stHealth.wifi == MS_ERR || stHealth.wifi == MS_OFF)) {
      snprintf(outMsg, outLen, "Err: Rete Stazione");
      return true;
    }
    if (stHealth.isStale) {
      snprintf(outMsg, outLen, "Diag non aggiornata");
      return true;
    }
    if (stHealth.errorCount > 0) {
      formatModuleSummary("Err:", MS_ERR, stHealth.errorCount, outMsg, outLen);
      return true;
    }
  }

  if (weather.lastPacketHadAnomaly) {
    snprintf(outMsg, outLen, "Dato meteo anomalo");
    return true;
  }

  if (stHealth.received && stHealth.warnCount > 0) {
    formatModuleSummary("Avv:", MS_WARN, stHealth.warnCount, outMsg, outLen);
    return false;
  }

  snprintf(outMsg, outLen, "E' tutto ok!");
  return false;
}

// ============================================================================
// 7. MODULO GRAFICO (INCLUSA SCHERMATA DI AVANZAMENTO OTA)
// ============================================================================

// Modalita' di alimentazione del controller ST7305: 0x38 = High Power Mode (32 Hz),
// 0x39 = Low Power Mode (1 Hz). L'inizializzazione U8g2 lascia sempre l'High Power Mode.
bool g_lcdLowPower = false;

void setLcdLowPowerMode(bool lowPower) {
  u8x8_t* u8x8 = u8g2.getU8x8();
  u8x8_cad_StartTransfer(u8x8);
  u8x8_cad_SendCmd(u8x8, lowPower ? 0x39 : 0x38);
  u8x8_cad_EndTransfer(u8x8);
  g_lcdLowPower = lowPower;
}

// Applica la modalita' del pannello adatta allo stato attuale (OTA = sempre High Power)
void applyLcdPowerMode() {
  bool wantLow = (POWER_LCD_LOW_POWER_MODE != 0) && !sysState.otaInProgress;
  setLcdLowPowerMode(wantLow);
}

// Applica il modem sleep Wi-Fi adatto allo stato attuale (OTA = radio sempre accesa)
void applyWifiSleepMode() {
  bool wantSleep = (POWER_WIFI_MODEM_SLEEP != 0) && !sysState.otaInProgress;
  WiFi.setSleep(wantSleep);
}

void initDisplayHardware() {
  if (RLCD_TE_PIN >= 0) pinMode(RLCD_TE_PIN, INPUT);
  SPI.begin(RLCD_SCK_PIN, -1, RLCD_MOSI_PIN, RLCD_CS_PIN);
  u8g2.setBusClock(20000000);
  u8g2.begin();
  u8g2.enableUTF8Print();
  applyLcdPowerMode();
  sysState.lastDisplayReinitMs = millis();
}

void refreshDisplayRegisters() {
  Serial.println("[RLCD] Refresh preventivo registri ST7305...");
  u8g2.initDisplay();
  u8g2.setPowerSave(0);
  applyLcdPowerMode();   // initDisplay() riporta il controller in High Power Mode
  sysState.lastDisplayReinitMs = millis();
  sysState.needsRedraw = true;
}

// ---------------------------------------------------------------------------
// Pagina OTA a schermo intero: si apre da sola all'avvio di un aggiornamento
// (ArduinoOTA.onStart) e mostra percentuale, barra, dati ricevuti, velocita',
// tempo trascorso/rimanente ed esito finale (completato o errore).
// ---------------------------------------------------------------------------
void formatMinSec(uint32_t sec, char* out, size_t len) {
  if (sec >= 3600UL) {
    snprintf(out, len, "%lu:%02lu:%02lu", (unsigned long)(sec / 3600UL),
             (unsigned long)((sec % 3600UL) / 60UL), (unsigned long)(sec % 60UL));
  } else {
    snprintf(out, len, "%lu:%02lu", (unsigned long)(sec / 60UL), (unsigned long)(sec % 60UL));
  }
}

void drawCenteredUTF8(int16_t y, const char* text) {
  int16_t w = u8g2.getUTF8Width(text);
  u8g2.drawUTF8((SCREEN_WIDTH - w) / 2, y, text);
}

void drawOtaScreen() {
  const uint32_t now = millis();

  u8g2.clearBuffer();
  u8g2.setDrawColor(1);

  // --- Barra del titolo (invertita) ---
  u8g2.drawBox(0, 0, SCREEN_WIDTH, 40);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_helvB14_tf);
  u8g2.drawUTF8(12, 28, "AGGIORNAMENTO OTA");
  u8g2.setFont(u8g2_font_helvB10_tf);
  const char* kind = otaUi.isFirmware ? "FIRMWARE" : "FILE SYSTEM";
  u8g2.drawUTF8(SCREEN_WIDTH - 12 - u8g2.getUTF8Width(kind), 26, kind);
  u8g2.setDrawColor(1);

  // --- Riga di stato ---
  char statusBuf[56];
  if (otaUi.phase == OTA_PHASE_ERROR) {
    snprintf(statusBuf, sizeof(statusBuf), "ERRORE: %s", otaUi.errorText);
  } else if (otaUi.phase == OTA_PHASE_DONE) {
    snprintf(statusBuf, sizeof(statusBuf), "Completato! Riavvio in corso...");
  } else if (otaUi.percent >= 100) {
    snprintf(statusBuf, sizeof(statusBuf), "Verifica dell'immagine...");
  } else {
    snprintf(statusBuf, sizeof(statusBuf), "Ricezione e scrittura in flash...");
  }

  u8g2.setFont(u8g2_font_helvB12_tf);
  int16_t stW = u8g2.getUTF8Width(statusBuf);
  if (stW > SCREEN_WIDTH - 24) {
    u8g2.setFont(u8g2_font_helvB10_tf);
    stW = u8g2.getUTF8Width(statusBuf);
  }
  if (otaUi.phase == OTA_PHASE_ERROR) {
    // Errore evidenziato in un riquadro pieno
    int16_t boxW = stW + 20;
    if (boxW > SCREEN_WIDTH - 8) boxW = SCREEN_WIDTH - 8;
    int16_t boxX = (SCREEN_WIDTH - boxW) / 2;
    u8g2.drawRBox(boxX, 52, boxW, 26, 3);
    u8g2.setDrawColor(0);
    u8g2.drawUTF8((SCREEN_WIDTH - stW) / 2, 70, statusBuf);
    u8g2.setDrawColor(1);
  } else {
    u8g2.drawUTF8((SCREEN_WIDTH - stW) / 2, 70, statusBuf);
  }

  // --- Percentuale grande ---
  uint8_t pct = (otaUi.percent > 100) ? 100 : otaUi.percent;
  char pctBuf[8];
  snprintf(pctBuf, sizeof(pctBuf), "%u%%", (unsigned)pct);
  u8g2.setFont(u8g2_font_helvB24_tf);
  drawCenteredUTF8(126, pctBuf);

  // --- Barra di avanzamento ---
  const int16_t barX = 24;
  const int16_t barY = 142;
  const int16_t barW = SCREEN_WIDTH - 48;
  const int16_t barH = 36;
  u8g2.drawFrame(barX, barY, barW, barH);
  u8g2.drawFrame(barX + 1, barY + 1, barW - 2, barH - 2);
  int16_t fillW = (int16_t)(((int32_t)(barW - 8) * pct) / 100);
  if (fillW > 0) {
    u8g2.drawBox(barX + 4, barY + 4, fillW, barH - 8);
  }
  // Tacche al 25/50/75% per leggere meglio la barra
  for (uint8_t q = 1; q <= 3; q++) {
    int16_t tx = barX + 4 + ((barW - 8) * q) / 4;
    u8g2.drawVLine(tx, barY + barH + 2, 5);
  }

  // --- Dettagli del trasferimento ---
  uint32_t elapsedMs = ((otaUi.phase == OTA_PHASE_ERROR) ? otaUi.resultSinceMs : now) - otaUi.startMs;
  if (otaUi.startMs == 0) elapsedMs = 0;
  uint32_t elapsedSec = elapsedMs / 1000UL;
  uint32_t speedBps   = (elapsedMs >= 500UL) ? (uint32_t)(((uint64_t)otaUi.progressBytes * 1000ULL) / elapsedMs) : 0;

  char line[48];
  char tBuf[16];
  u8g2.setFont(u8g2_font_helvR10_tf);

  if (otaUi.totalBytes > 0) {
    snprintf(line, sizeof(line), "Dati: %lu / %lu KB",
             (unsigned long)(otaUi.progressBytes / 1024UL), (unsigned long)(otaUi.totalBytes / 1024UL));
  } else {
    snprintf(line, sizeof(line), "Dati: -- KB");
  }
  u8g2.drawUTF8(barX, 210, line);

  if (speedBps > 0) {
    snprintf(line, sizeof(line), "Velocita': %lu KB/s", (unsigned long)(speedBps / 1024UL));
  } else {
    snprintf(line, sizeof(line), "Velocita': --");
  }
  u8g2.drawUTF8(barX + barW - u8g2.getUTF8Width(line), 210, line);

  formatMinSec(elapsedSec, tBuf, sizeof(tBuf));
  snprintf(line, sizeof(line), "Trascorso: %s", tBuf);
  u8g2.drawUTF8(barX, 232, line);

  if (otaUi.phase == OTA_PHASE_RUNNING && speedBps > 0 && otaUi.totalBytes > otaUi.progressBytes) {
    formatMinSec((otaUi.totalBytes - otaUi.progressBytes) / speedBps, tBuf, sizeof(tBuf));
    snprintf(line, sizeof(line), "Rimanente: ~%s", tBuf);
  } else if (otaUi.phase == OTA_PHASE_DONE) {
    snprintf(line, sizeof(line), "Rimanente: 0:00");
  } else {
    snprintf(line, sizeof(line), "Rimanente: --");
  }
  u8g2.drawUTF8(barX + barW - u8g2.getUTF8Width(line), 232, line);

  // --- Piede ---
  u8g2.drawHLine(0, 252, SCREEN_WIDTH);
  u8g2.drawHLine(0, 253, SCREEN_WIDTH);
  u8g2.setFont(u8g2_font_helvR08_tf);
  if (otaUi.phase == OTA_PHASE_ERROR) {
    uint32_t shown = now - otaUi.resultSinceMs;
    uint32_t remSec = (shown < OTA_ERROR_SCREEN_MS) ? (OTA_ERROR_SCREEN_MS - shown + 999UL) / 1000UL : 0;
    snprintf(line, sizeof(line), "Firmware attuale invariato. Ritorno al meteo tra %lus", (unsigned long)remSec);
    drawCenteredUTF8(272, line);
    drawCenteredUTF8(290, "Premi un tasto per chiudere subito");
  } else {
    drawCenteredUTF8(272, "Non togliere l'alimentazione al display");
    IPAddress ip = WiFi.localIP();
    snprintf(line, sizeof(line), "%s.local  (%u.%u.%u.%u)", OTA_HOSTNAME, ip[0], ip[1], ip[2], ip[3]);
    drawCenteredUTF8(290, line);
  }

  u8g2.sendBuffer();
  otaUi.lastDrawMs   = millis();
  otaUi.lastDrawnPct = pct;
}

const char* otaErrorToText(ota_error_t error) {
  switch (error) {
    case OTA_AUTH_ERROR:    return "password OTA errata";
    case OTA_BEGIN_ERROR:   return "spazio flash insufficiente";
    case OTA_CONNECT_ERROR: return "connessione non riuscita";
    case OTA_RECEIVE_ERROR: return "ricezione interrotta";
    case OTA_END_ERROR:     return "verifica immagine fallita";
    default:                return "errore sconosciuto";
  }
}

// Chiude la schermata di esito errore e torna alla pagina meteo
void closeOtaScreen() {
  otaUi.phase = OTA_PHASE_IDLE;
  sysState.otaInProgress = false;
  applyLcdPowerMode();     // Ripristina il risparmio energetico sospeso durante l'OTA
  applyWifiSleepMode();
  sysState.currentPage   = PAGE_WEATHER;
  sysState.needsRedraw   = true;
}

void drawCommonHeader() {
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_helvB10_tf);

  char leftHeader[44];
  if (sysState.currentPage == PAGE_WEATHER) {
    if (weather.hasEverReceived) {
      snprintf(leftHeader, sizeof(leftHeader), "[1/3] Agg: %s", weather.lastUpdateTimestamp);
    } else {
      snprintf(leftHeader, sizeof(leftHeader), "[1/3] %s", weather.lastUpdateTimestamp);
    }
  } else if (sysState.currentPage == PAGE_DIAGNOSTICS) {
    snprintf(leftHeader, sizeof(leftHeader), "[2/3] STATO STAZIONE");
  } else {
    snprintf(leftHeader, sizeof(leftHeader), "[3/3] DETTAGLI");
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

// Temperatura percepita (temperatura apparente di Steadman, versione all'ombra
// senza vento, come usata dal Bureau of Meteorology australiano):
//   AT = T + 0.33 * e - 4.0   con e = pressione di vapore in hPa
// La stazione non misura il vento, quindi il termine -0.70 * v e' omesso.
float computeFeelsLike(float tempC, float rh) {
  float e = (rh / 100.0f) * 6.105f * expf(17.27f * tempC / (237.7f + tempC));
  return tempC + 0.33f * e - 4.0f;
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
  int16_t dewLineY    = centerTopY + centerH - 48;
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
  char feelStr[32];
  if (weather.tempOk && weather.humOk) {
    float fVal = computeFeelsLike(weather.temperature, weather.humidity);
    if (fabsf(fVal) < 0.05f) fVal = 0.0f;
    snprintf(feelStr, sizeof(feelStr), "Percepita: %.1f °C", fVal);
  } else {
    snprintf(feelStr, sizeof(feelStr), "Percepita: --.- °C");
  }

  u8g2.setFont(u8g2_font_helvB10_tf);
  int16_t feelW = u8g2.getUTF8Width(feelStr);
  u8g2.drawUTF8(leftX + (leftW - feelW) / 2, dewLineY + 19, feelStr);
  int16_t dewW = u8g2.getUTF8Width(dewStr);
  u8g2.drawUTF8(leftX + (leftW - dewW) / 2, dewLineY + 38, dewStr);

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
  // I riquadri inferiori riprendono le stesse colonne di quelli superiori,
  // cosi' la separazione verticale forma un'unica linea dritta.

  char rainStr[24];
  char rainDailyStr[24];
  snprintf(rainStr,      sizeof(rainStr),      weather.rainOk      ? "%.1f mm" : "-.- mm", weather.watermm);
  snprintf(rainDailyStr, sizeof(rainDailyStr), weather.rainDailyOk ? "%.1f mm" : "-.- mm", weather.watermmdaily);

  drawMetricBox(leftX,  footY, leftW,  footH, weather.rainCardTitle, rainStr);
  drawMetricBox(rightX, footY, rightW, footH, "PIOGGIA 24H", rainDailyStr);
}

// Formatta una durata in forma compatta ("45s", "12 min", "3h 05m", "2g 04h")
void formatDuration(uint32_t sec, char* out, size_t len) {
  if (sec < 60UL) {
    snprintf(out, len, "%lus", (unsigned long)sec);
  } else if (sec < 3600UL) {
    snprintf(out, len, "%lu min", (unsigned long)(sec / 60UL));
  } else if (sec < 86400UL) {
    snprintf(out, len, "%luh %02lum", (unsigned long)(sec / 3600UL), (unsigned long)((sec % 3600UL) / 60UL));
  } else {
    snprintf(out, len, "%lug %02luh", (unsigned long)(sec / 86400UL), (unsigned long)((sec % 86400UL) / 3600UL));
  }
}

// Eta' dell'ultimo report diagnostico: usa il timestamp della stazione se disponibile
// (gestisce correttamente i messaggi "retained" vecchi ricevuti all'avvio del display)
uint32_t getDiagAgeSec() {
  time_t nowEpoch = 0;
  if (stHealth.stationEpoch > 0 && isSystemTimeValid(nullptr, &nowEpoch) &&
      (uint32_t)nowEpoch >= stHealth.stationEpoch) {
    return (uint32_t)nowEpoch - stHealth.stationEpoch;
  }
  return (uint32_t)(millis() - stHealth.lastRxMillis) / 1000UL;
}

uint32_t getDiagStaleTimeoutMs() {
  // Almeno 3 cicli di lettura persi (+5 min di tolleranza), mai meno del timeout dati meteo
  uint32_t byInterval = ((uint32_t)stHealth.intervalMin * 3UL + 5UL) * 60UL * 1000UL;
  return (byInterval > STALE_DATA_TIMEOUT_MS) ? byInterval : STALE_DATA_TIMEOUT_MS;
}

void badgeForStatus(ModStatus st, const char*& text, bool& filled, bool& doubleFrame) {
  filled = false;
  doubleFrame = true;
  switch (st) {
    case MS_OK:      text = "OK";   break;
    case MS_ERR:     text = "ERR";  filled = true; break;
    case MS_WARN:    text = "AVV";  filled = true; break;
    case MS_STANDBY: text = "STBY"; doubleFrame = false; break;
    case MS_OFF:     text = "OFF";  doubleFrame = false; break;
    default:         text = "--";   break;
  }
}

void drawDiagModuleCard(int16_t x, int16_t y, int16_t w, int16_t h,
                        const char* moduleTitle, const char* subDesc, ModStatus st) {
  u8g2.setDrawColor(1);
  u8g2.drawFrame(x, y, w, h);
  u8g2.drawFrame(x + 1, y + 1, w - 2, h - 2);

  u8g2.setFont(u8g2_font_helvB10_tf);
  u8g2.drawUTF8(x + 8, y + 20, moduleTitle);

  u8g2.setFont(u8g2_font_helvR08_tf);
  u8g2.drawUTF8(x + 8, y + 37, subDesc);

  const char* badgeText;
  bool filled, doubleFrame;
  badgeForStatus(st, badgeText, filled, doubleFrame);

  u8g2.setFont(u8g2_font_helvB10_tf);
  const int16_t bh = 22;
  int16_t bw = u8g2.getUTF8Width(badgeText) + 14;
  if (bw < 48) bw = 48;
  int16_t bx = x + w - bw - 7;
  int16_t by = y + (h - bh) / 2;
  int16_t tw = u8g2.getUTF8Width(badgeText);

  if (filled) {
    u8g2.drawRBox(bx, by, bw, bh, 3);
    u8g2.setDrawColor(0);
    u8g2.drawUTF8(bx + (bw - tw) / 2, by + 16, badgeText);
    u8g2.setDrawColor(1);
  } else {
    u8g2.drawRFrame(bx, by, bw, bh, 3);
    if (doubleFrame) u8g2.drawRFrame(bx + 1, by + 1, bw - 2, bh - 2, 2);
    u8g2.drawUTF8(bx + (bw - tw) / 2, by + 16, badgeText);
  }
}

// Sottotitolo descrittivo di ogni modulo (max ~20 caratteri per stare nella card)
void buildModuleSubtitle(uint8_t mod, char* out, size_t len) {
  ModStatus st = getModuleStatus(mod);
  switch (mod) {
    case MOD_SHT:
      if (stHealth.shtSamples >= 0) snprintf(out, len, "Temp/Umid. %d/5 camp.", stHealth.shtSamples);
      else snprintf(out, len, "Temp / Umidita'");
      break;
    case MOD_BMP:
      if (stHealth.bmpSamples >= 0) snprintf(out, len, "Pressione %d/5 camp.", stHealth.bmpSamples);
      else snprintf(out, len, "Pressione Atm.");
      break;
    case MOD_RTC:
      if (stHealth.rtc == MS_ERR)              snprintf(out, len, "Orologio assente");
      else if (stHealth.rtcBattery == MS_WARN) snprintf(out, len, "Batteria da cambiare");
      else if (!isnan(stHealth.rtcTemp))       snprintf(out, len, "DS3231 %.1f °C", stHealth.rtcTemp);
      else                                     snprintf(out, len, "Orologio Hardware");
      break;
    case MOD_ETH:
      if (st == MS_OK && stHealth.ethSpeed > 0) snprintf(out, len, "LAN %d Mbps", stHealth.ethSpeed);
      else if (st == MS_OK)                     snprintf(out, len, "Rete cablata LAN");
      else if (stHealth.wifi == MS_OK)          snprintf(out, len, "Guasto (usa WiFi)");
      else if (st == MS_UNKNOWN)                snprintf(out, len, "Rete cablata LAN");
      else                                      snprintf(out, len, "Nessun collegamento");
      break;
    case MOD_WIFI:
      if (st == MS_OK && stHealth.wifiRssi != 0) snprintf(out, len, "Attivo %d dBm", stHealth.wifiRssi);
      else if (st == MS_OK)                      snprintf(out, len, "Rete wireless attiva");
      else if (st == MS_STANDBY)                 snprintf(out, len, "Riserva (ETH ok)");
      else if (st == MS_OFF)                     snprintf(out, len, "Non configurato");
      else if (st == MS_UNKNOWN)                 snprintf(out, len, "Rete Wireless Staz.");
      else                                       snprintf(out, len, "Connessione fallita");
      break;
    case MOD_NTP:
      if (st == MS_WARN && stHealth.ntpSync[0] != '\0') snprintf(out, len, "Fallito, ult. %.5s", stHealth.ntpSync + 5);
      else if (st == MS_ERR)                            snprintf(out, len, "Ora non affidabile");
      else if (strlen(stHealth.ntpSync) == 10)          snprintf(out, len, "Sync %c%c/%c%c",
                                                                 stHealth.ntpSync[8], stHealth.ntpSync[9],
                                                                 stHealth.ntpSync[5], stHealth.ntpSync[6]);
      else                                              snprintf(out, len, "Sincronizz. orario");
      break;
    case MOD_BLYNK:
      snprintf(out, len, "%s", (st == MS_OFF) ? "Disabilitato" : "Cloud + OTA");
      break;
    case MOD_PWS:
      if (st == MS_OFF)                                snprintf(out, len, "Disabilitato");
      else if (st == MS_ERR && stHealth.pwsCode != 0)  snprintf(out, len, "PWSWeather (%d)", stHealth.pwsCode);
      else                                             snprintf(out, len, "PWSWeather");
      break;
    case MOD_RAIN:
      if (stHealth.rain == MS_ERR)       snprintf(out, len, "Config. non valida");
      else if (stHealth.rain == MS_WARN) snprintf(out, len, "Reed bloccato?");
      else if (stHealth.rainSpikes >= 0) snprintf(out, len, "Disturbi filtr.: %ld", (long)stHealth.rainSpikes);
      else                               snprintf(out, len, "Pluviometro");
      break;
    case MOD_REPORT: {
      if (!stHealth.received) { snprintf(out, len, "Mai ricevuto"); break; }
      char age[16];
      formatDuration(getDiagAgeSec(), age, sizeof(age));
      if (stHealth.isStale)                snprintf(out, len, "Fermo da %s", age);
      else if (stHealth.missedReports > 0) snprintf(out, len, "Persi: %ld", (long)stHealth.missedReports);
      else                                 snprintf(out, len, "Ricevuto %s fa", age);
      break;
    }
    default:
      out[0] = '\0';
      break;
  }
}

void drawDiagnosticsPage() {
  static const char* const titles[MOD_COUNT] = {
    "SENSORE SHT", "SENSORE BMP", "MODULO RTC", "ETHERNET", "WI-FI STAZ.",
    "ORARIO NTP", "CLOUD BLYNK", "PWS WEATHER", "PLUVIOMETRO", "REPORT MQTT"
  };
  const int16_t colW   = 188;
  const int16_t cardH  = 48;
  const int16_t gapX   = 8;
  const int16_t gapY   = 4;
  const int16_t startX = 8;
  const int16_t startY = 36;

  for (uint8_t m = 0; m < MOD_COUNT; m++) {
    int16_t col = m % 2;
    int16_t row = m / 2;
    char sub[28];
    buildModuleSubtitle(m, sub, sizeof(sub));
    ModStatus st = stHealth.received ? getModuleStatus(m) : MS_UNKNOWN;
    drawDiagModuleCard(startX + col * (colW + gapX), startY + row * (cardH + gapY),
                       colW, cardH, titles[m], sub, st);
  }
}

void drawPanelHeader(int16_t x, int16_t y, int16_t w, int16_t h, const char* title) {
  u8g2.setDrawColor(1);
  u8g2.drawFrame(x, y, w, h);
  u8g2.drawFrame(x + 1, y + 1, w - 2, h - 2);
  u8g2.drawBox(x + 2, y + 2, w - 4, 20);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_helvB08_tf);
  u8g2.drawUTF8(x + 8, y + 16, title);
  u8g2.setDrawColor(1);
}

void drawDetailsPage() {
  const int16_t x = 8;
  const int16_t w = SCREEN_WIDTH - 16;
  const int16_t lineH = 14;
  char line[96];

  // ---- Pannello stazione ----
  const int16_t stY = 36;
  const int16_t stH = 156;
  char title[72];
  const char* overall = !stHealth.received        ? "N/D"
                        : stHealth.parseError     ? "JSON non valido"
                        : stHealth.errorCount > 0 ? "ERRORE"
                        : stHealth.warnCount > 0  ? "AVVISO"
                                                  : "OK";
  snprintf(title, sizeof(title), "STAZIONE METEO | FW %s | Stato: %s", stHealth.fw, overall);
  drawPanelHeader(x, stY, w, stH, title);

  int16_t ty = stY + 36;
  u8g2.setFont(u8g2_font_helvR08_tf);

  if (!stHealth.received) {
    u8g2.drawUTF8(x + 8, ty, "Nessun report diagnostico ricevuto dalla stazione.");
  } else {
    char age[16];
    formatDuration(getDiagAgeSec(), age, sizeof(age));
    if (stHealth.intervalMin > 0) {
      snprintf(line, sizeof(line), "Ultimo report: %s (%s fa) | Ciclo ogni %d min",
               stHealth.stationTime[0] ? stHealth.stationTime : stHealth.lastDiagTimestamp, age, stHealth.intervalMin);
    } else {
      snprintf(line, sizeof(line), "Ultimo report: %s (%s fa)", stHealth.lastDiagTimestamp, age);
    }
    u8g2.drawUTF8(x + 8, ty, line); ty += lineH;

    if (!stHealth.extended) {
      u8g2.drawUTF8(x + 8, ty, "Report storico: aggiornare il firmware stazione");
      ty += lineH;
      u8g2.drawUTF8(x + 8, ty, "a v0.5.0+ per i dettagli estesi.");
      ty += lineH;
    } else {
      if (stHealth.ethSpeed > 0) {
        snprintf(line, sizeof(line), "Rete: %s %s (%d Mbps)", stHealth.netIf, stHealth.ip, stHealth.ethSpeed);
      } else if (stHealth.wifiRssi != 0) {
        snprintf(line, sizeof(line), "Rete: %s %s (%d dBm)", stHealth.netIf, stHealth.ip, stHealth.wifiRssi);
      } else {
        snprintf(line, sizeof(line), "Rete: %s %s", stHealth.netIf, stHealth.ip);
      }
      u8g2.drawUTF8(x + 8, ty, line); ty += lineH;

      snprintf(line, sizeof(line), "Ultimo avvio: %s | Risveglio: %s | Cicli: %ld",
               stHealth.resetReason, stHealth.wakeCause, (long)stHealth.cycles);
      u8g2.drawUTF8(x + 8, ty, line); ty += lineH;

      snprintf(line, sizeof(line), "Timeout anti-blocco: %ld | Report persi: %ld | Veglia: %.1f s",
               (long)stHealth.safetyResets, (long)stHealth.missedReports,
               stHealth.awakeMs >= 0 ? stHealth.awakeMs / 1000.0f : 0.0f);
      u8g2.drawUTF8(x + 8, ty, line); ty += lineH;

      char rtcT[16];
      if (!isnan(stHealth.rtcTemp)) snprintf(rtcT, sizeof(rtcT), "%.1f °C", stHealth.rtcTemp);
      else snprintf(rtcT, sizeof(rtcT), "--");
      snprintf(line, sizeof(line), "RAM: %ld KB | Temp. scheda (RTC): %s | Disturbi pluv.: %ld",
               (long)(stHealth.freeHeap >= 0 ? stHealth.freeHeap / 1024 : -1), rtcT, (long)stHealth.rainSpikes);
      u8g2.drawUTF8(x + 8, ty, line); ty += lineH;

      snprintf(line, sizeof(line), "Campioni SHT/BMP: %d/%d | NTP: %s | PWS HTTP: %d",
               stHealth.shtSamples, stHealth.bmpSamples,
               stHealth.ntpSync[0] ? stHealth.ntpSync : "--", stHealth.pwsCode);
      u8g2.drawUTF8(x + 8, ty, line); ty += lineH;
    }

    u8g2.setFont(u8g2_font_helvB08_tf);
    snprintf(line, sizeof(line), "Errori: %s", stHealth.errorCount ? stHealth.errorList : "nessuno");
    u8g2.drawUTF8(x + 8, ty, line); ty += lineH;
    snprintf(line, sizeof(line), "Avvisi: %s", stHealth.warnCount ? stHealth.warnList : "nessuno");
    u8g2.drawUTF8(x + 8, ty, line);
  }

  // ---- Pannello display ----
  const int16_t dY = stY + stH + 6;
  const int16_t dH = SCREEN_HEIGHT - dY - 6;
  snprintf(title, sizeof(title), "DISPLAY (%s.local)", OTA_HOSTNAME);
  drawPanelHeader(x, dY, w, dH, title);

  u8g2.setFont(u8g2_font_helvR08_tf);
  ty = dY + 36;
  if (sysState.wifiConnected) {
    IPAddress ip = WiFi.localIP();
    snprintf(line, sizeof(line), "IP: %u.%u.%u.%u (%ld dBm) | MQTT: %s",
             ip[0], ip[1], ip[2], ip[3], (long)WiFi.RSSI(),
             sysState.mqttConnected ? "OK" : "OFFLINE");
  } else {
    snprintf(line, sizeof(line), "WiFi ESP: DISCONNESSO | MQTT: OFFLINE");
  }
  u8g2.drawUTF8(x + 8, ty, line); ty += lineH;

  uint32_t remSec = 0;
  uint32_t elapsedP = (uint32_t)(millis() - sysState.page2EnteredMs);
  if (elapsedP < PAGE2_AUTO_RETURN_MS) {
    remSec = (PAGE2_AUTO_RETURN_MS - elapsedP + 999UL) / 1000UL;
  }
  char up[16];
  formatDuration(millis() / 1000UL, up, sizeof(up));
  snprintf(line, sizeof(line), "Uptime: %s | RAM: %luKB | Auto-esc: %lus",
           up, (unsigned long)(ESP.getFreeHeap() / 1024UL), (unsigned long)remSec);
  u8g2.drawUTF8(x + 8, ty, line); ty += lineH;

  snprintf(line, sizeof(line), "Diag ricevuta: %s", stHealth.lastDiagTimestamp);
  u8g2.drawUTF8(x + 8, ty, line); ty += lineH;

  snprintf(line, sizeof(line), "Risparmio: CPU %lu MHz | WiFi sleep: %s | LCD: %s",
           (unsigned long)getCpuFrequencyMhz(),
           (POWER_WIFI_MODEM_SLEEP != 0 && !sysState.otaInProgress) ? "ON" : "OFF",
           g_lcdLowPower ? "Low Power 1Hz" : "High Power");
  u8g2.drawUTF8(x + 8, ty, line);
}

void renderScreen() {
  if (otaUi.phase != OTA_PHASE_IDLE) {
    drawOtaScreen();   // La pagina OTA ha la precedenza su tutte le altre
    return;
  }
  u8g2.clearBuffer();
  drawCommonHeader();

  if (sysState.currentPage == PAGE_WEATHER) {
    drawWeatherPage();
  } else if (sysState.currentPage == PAGE_DIAGNOSTICS) {
    drawDiagnosticsPage();
  } else {
    drawDetailsPage();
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

  ModStatus prevMods[MOD_COUNT];
  for (uint8_t m = 0; m < MOD_COUNT; m++) prevMods[m] = getModuleStatus(m);
  bool prevParseError = stHealth.parseError;
  bool prevReceived   = stHealth.received;

  stHealth.received     = true;
  stHealth.lastRxMillis = millis();
  stHealth.isStale      = false;

  if (err || !doc.is<JsonObjectConst>()) {
    stHealth.parseError   = true;
    stHealth.stationEpoch = 0;  // L'eta' del report si basa ora sulla ricezione locale
  } else {
    JsonObjectConst root = doc.as<JsonObjectConst>();
    stHealth.parseError = false;
    stHealth.extended   = !root["status"].isNull();

    // Chiavi storiche (presenti in tutte le versioni del firmware stazione)
    stHealth.sht   = extractStatus(root["shtstatus"],   true);
    stHealth.bmp   = extractStatus(root["bmpstatus"],   true);
    stHealth.rtc   = extractStatus(root["rtcstatus"],   true);
    stHealth.eth   = extractStatus(root["ethstatus"],   true);
    stHealth.wifi  = extractStatus(root["wifistatus"],  true);
    stHealth.blynk = extractStatus(root["blynkstatus"], true);

    if (!stHealth.extended) {
      // Firmware stazione <= 0.4.x: l'interfaccia di rete non usata viene riportata come "Errore"
      if (stHealth.eth == MS_OK && stHealth.wifi == MS_ERR) stHealth.wifi = MS_STANDBY;
      if (stHealth.wifi == MS_OK && stHealth.eth == MS_ERR) stHealth.eth = MS_WARN;
    }

    // Nuovi sottosistemi (firmware stazione >= 0.5.0)
    stHealth.rtcBattery = extractStatus(root["rtcbattery"],   false);
    stHealth.ntp        = extractStatus(root["ntpstatus"],    false);
    stHealth.pws        = extractStatus(root["pwsstatus"],    false);
    stHealth.rain       = extractStatus(root["rainstatus"],   false);
    stHealth.report     = stHealth.extended ? extractStatus(root["reportstatus"], false) : MS_OK;

    stHealth.shtSamples    = (int16_t)extractInt(root["shtsamples"], -1);
    stHealth.bmpSamples    = (int16_t)extractInt(root["bmpsamples"], -1);
    stHealth.rainSpikes    = extractInt(root["rainspikes"], -1);
    stHealth.ethSpeed      = (int16_t)extractInt(root["ethspeed"], -1);
    stHealth.wifiRssi      = (int16_t)extractInt(root["wifirssi"], 0);
    stHealth.pwsCode       = (int16_t)extractInt(root["pwscode"], 0);
    stHealth.missedReports = extractInt(root["missedreports"], -1);
    stHealth.safetyResets  = extractInt(root["safetyresets"], -1);
    stHealth.cycles        = extractInt(root["cycles"], -1);
    stHealth.awakeMs       = extractInt(root["awakems"], -1);
    stHealth.freeHeap      = extractInt(root["freeheap"], -1);
    stHealth.intervalMin   = (int16_t)extractInt(root["interval"], 0);
    int32_t ts             = extractInt(root["ts"], 0);
    stHealth.stationEpoch  = (ts > 1735689600L) ? (uint32_t)ts : 0;

    float rtcT = NAN;
    stHealth.rtcTemp = extractValidatedFloat(root["rtctemp"], -40.0f, 85.0f, rtcT) ? rtcT : NAN;

    extractText(root["netif"],       stHealth.netIf,       sizeof(stHealth.netIf),       "--");
    extractText(root["ip"],          stHealth.ip,          sizeof(stHealth.ip),          "");
    extractText(root["ntpsync"],     stHealth.ntpSync,     sizeof(stHealth.ntpSync),     "");
    extractText(root["fw"],          stHealth.fw,          sizeof(stHealth.fw),          "--");
    extractText(root["resetreason"], stHealth.resetReason, sizeof(stHealth.resetReason), "--");
    extractText(root["wakecause"],   stHealth.wakeCause,   sizeof(stHealth.wakeCause),   "--");
    extractText(root["time"],        stHealth.stationTime, sizeof(stHealth.stationTime), "");
    if (strcmp(stHealth.ntpSync, "N/D") == 0) stHealth.ntpSync[0] = '\0';

    if (!formatCurrentTimeStr(stHealth.lastDiagTimestamp, sizeof(stHealth.lastDiagTimestamp))) {
      snprintf(stHealth.lastDiagTimestamp, sizeof(stHealth.lastDiagTimestamp), "Ricevuto");
    }

    // Un messaggio "retained" puo' essere vecchio: verifica subito l'eta' reale del report
    if ((uint64_t)getDiagAgeSec() * 1000ULL >= getDiagStaleTimeoutMs()) {
      stHealth.isStale = true;
    }
  }

  recomputeHealthSummary();

  bool stateChanged = (prevReceived != stHealth.received) || (prevParseError != stHealth.parseError);
  for (uint8_t m = 0; m < MOD_COUNT && !stateChanged; m++) {
    stateChanged = (prevMods[m] != getModuleStatus(m));
  }

  if (stateChanged || sysState.currentPage != PAGE_WEATHER) {
    sysState.needsRedraw = true;
  }
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  if (topic == nullptr || payload == nullptr || length == 0 || length > MQTT_MAX_PAYLOAD) return;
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
  if (sysState.currentPage != PAGE_WEATHER) {
    sysState.page2EnteredMs = millis();  // Il timer di auto-ritorno riparte ad ogni cambio pagina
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
        if (otaUi.phase == OTA_PHASE_ERROR) {   // Un tasto chiude subito la schermata di errore OTA
          closeOtaScreen();
          return;
        }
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
  if (sysState.currentPage == PAGE_WEATHER) return;
  if ((uint32_t)(millis() - sysState.page2EnteredMs) >= PAGE2_AUTO_RETURN_MS) {
    Serial.println("[UI] 60s trascorsi su pagina diagnostica -> ritorno automatico a Pagina 1.");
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
    esp_task_wdt_reset();
    sysState.otaInProgress = true;
    applyWifiSleepMode();    // Radio sempre accesa: trasferimento piu' veloce e stabile
    applyLcdPowerMode();     // Pannello in High Power Mode: avanzamento ben visibile
    otaUi.phase         = OTA_PHASE_RUNNING;
    otaUi.isFirmware    = (ArduinoOTA.getCommand() == U_FLASH);
    otaUi.percent       = 0;
    otaUi.progressBytes = 0;
    otaUi.totalBytes    = 0;
    otaUi.startMs       = millis();
    otaUi.lastDrawnPct  = -1;
    otaUi.errorText[0]  = '\0';
    Serial.printf("[OTA] Avvio aggiornamento %s...\n", otaUi.isFirmware ? "firmware" : "file system");
    drawOtaScreen();
  });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    esp_task_wdt_reset();
    if (total == 0) return;
    otaUi.progressBytes = progress;
    otaUi.totalBytes    = total;
    uint8_t pct = (uint8_t)(((uint64_t)progress * 100ULL) / total);
    if (pct > 100) pct = 100;
    otaUi.percent = pct;
    // Ridisegna solo se la percentuale e' cambiata e al massimo ogni 300 ms,
    // per non rallentare il trasferimento TCP (sempre al 100%)
    bool pctChanged = ((int16_t)pct != otaUi.lastDrawnPct);
    bool intervalOk = ((uint32_t)(millis() - otaUi.lastDrawMs) >= OTA_DRAW_MIN_INTERVAL_MS);
    if (pctChanged && (intervalOk || pct == 100)) {
      drawOtaScreen();
    }
  });

  ArduinoOTA.onEnd([]() {
    esp_task_wdt_reset();
    otaUi.phase         = OTA_PHASE_DONE;
    otaUi.percent       = 100;
    if (otaUi.totalBytes > 0) otaUi.progressBytes = otaUi.totalBytes;
    Serial.println("\n[OTA] Completato! Riavvio in corso...");
    drawOtaScreen();
  });

  ArduinoOTA.onError([](ota_error_t error) {
    esp_task_wdt_reset();
    // Un errore di autenticazione arriva prima di onStart: la pagina si apre comunque
    if (otaUi.phase == OTA_PHASE_IDLE) {
      otaUi.isFirmware    = (ArduinoOTA.getCommand() == U_FLASH);
      otaUi.percent       = 0;
      otaUi.progressBytes = 0;
      otaUi.totalBytes    = 0;
      otaUi.startMs       = 0;
    }
    sysState.otaInProgress = true;   // Resta true finche' la schermata di errore e' visibile
    applyLcdPowerMode();
    otaUi.phase         = OTA_PHASE_ERROR;
    otaUi.resultSinceMs = millis();
    snprintf(otaUi.errorText, sizeof(otaUi.errorText), "%s", otaErrorToText(error));
    Serial.printf("[OTA] Errore (%u): %s\n", (unsigned)error, otaUi.errorText);
    drawOtaScreen();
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
        applyWifiSleepMode();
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

  if (stHealth.received && !stHealth.isStale && !stHealth.parseError) {
    if ((uint64_t)getDiagAgeSec() * 1000ULL >= getDiagStaleTimeoutMs()) {
      stHealth.isStale = true;
      recomputeHealthSummary();
      sysState.needsRedraw = true;
    }
  }

  // Aggiornamento periodico delle pagine diagnostiche (eta' report, uptime, countdown auto-ritorno)
  static uint32_t lastDiagRefreshMs = 0;
  if (sysState.currentPage != PAGE_WEATHER && (uint32_t)(now - lastDiagRefreshMs) >= 5000UL) {
    lastDiagRefreshMs = now;
    sysState.needsRedraw = true;
  }

  if (!sysState.otaInProgress &&
      (uint32_t)(now - sysState.lastDisplayReinitMs) >= DISPLAY_REINIT_INTERVAL_MS) {
    refreshDisplayRegisters();
  }
}

// Schermata di errore OTA: countdown visibile e chiusura automatica dopo 10s
void handleOtaErrorScreen() {
  if (otaUi.phase != OTA_PHASE_ERROR) return;
  uint32_t now = millis();
  if ((uint32_t)(now - otaUi.resultSinceMs) >= OTA_ERROR_SCREEN_MS) {
    Serial.println("[OTA] Chiusura schermata di errore, ritorno a Pagina 1.");
    closeOtaScreen();
  } else if ((uint32_t)(now - otaUi.lastDrawMs) >= 1000UL) {
    sysState.needsRedraw = true;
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
  // Frequenza ridotta impostata subito, prima di avviare Wi-Fi e periferiche
  setCpuFrequencyMhz(POWER_CPU_FREQ_MHZ);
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
  applyWifiSleepMode();
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  lastWifiAttemptMs = millis();

  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setKeepAlive(60);
  mqttClient.setSocketTimeout(3);
  mqttClient.setBufferSize(MQTT_MAX_PAYLOAD + 128);
  mqttClient.setCallback(onMqttMessage);

  initHardwareWatchdog();
  Serial.printf("[PWR] CPU %lu MHz | WiFi modem sleep %s | RLCD %s\n",
                (unsigned long)getCpuFrequencyMhz(),
                POWER_WIFI_MODEM_SLEEP ? "ON" : "OFF",
                g_lcdLowPower ? "Low Power Mode" : "High Power Mode");
}

void loop() {
  esp_task_wdt_reset();

  pollButton(btnKey);
  pollButton(btnBoot);
  handlePage2AutoReturn();

  handleWiFiAndNtp();
  handleMqtt();
  handleMaintenanceAndWatchdogs();

  handleOtaErrorScreen();

  if (sysState.needsRedraw) {
    sysState.needsRedraw = false;
    renderScreen();
  }

  delay(POWER_LOOP_DELAY_MS);
}