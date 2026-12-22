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
 *  - Batteria 18650: tensione, percentuale e icona di stato; rilevamento dell'alimentazione USB
 *    (pin di rilevamento opzionale o stima dalla tensione)
 *  - Modalita' "risparmio energetico" a batteria: deep sleep tra un aggiornamento e l'altro,
 *    risvegli allineati al ciclo della stazione, immagine mantenuta dal pannello durante il sonno
 *  - OTA anche a batteria: finestra di aggiornamento da tasto (5 s) o da comando MQTT
 *  - Stato del display (batteria, alimentazione, modalita') pubblicato via MQTT
 *  - Frecce di tendenza di temperatura (ultima ora) e pressione (ultime 3 ore)
 *  - Animazione di carica: schermata "In carica" all'aggancio dell'USB e icona animata
 *  - Stima dell'autonomia residua della batteria (modello di consumo, poi consumo misurato)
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
#include <esp_sleep.h>
#include <esp_system.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #include <esp32-hal-periman.h>
  #include <esp_adc/adc_oneshot.h>
  #include <esp32s3/ulp.h>
  #include <ulp_adc.h>
  #include <soc/rtc_cntl_reg.h>
  #include <soc/io_mux_reg.h>
  #include <soc/usb_serial_jtag_struct.h>
  #include <esp_rom_sys.h>
#endif

#define FW_VERSION "1.2.0"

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
// Topic del display: stato pubblicato (retained) e comandi ricevuti
// Comando "ota" (retained) su MQTT_CMD_TOPIC = apre la finestra di aggiornamento al prossimo risveglio
const char* MQTT_STATUS_TOPIC  = "wdisplay/status";
const char* MQTT_CMD_TOPIC     = "wdisplay/cmd";

// IP statico opzionale (velocizza la connessione a ogni risveglio a batteria). "" = DHCP.
const char* STATIC_IP          = "";   // es. "192.168.1.50"
const char* STATIC_GATEWAY     = "";   // es. "192.168.1.1"
const char* STATIC_SUBNET      = "255.255.255.0";
const char* STATIC_DNS         = "";   // "" = usa il gateway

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

// ----------------------------------------------------------------------------
// Batteria e modalita' "risparmio energetico" (vedi README, sezione Batteria)
// ----------------------------------------------------------------------------
// Politica: 0 = automatica (risparmio solo a batteria), 1 = sempre acceso (come prima),
//           2 = sempre in risparmio (anche con l'USB collegata, se c'e' la batteria)
#define POWER_MODE_POLICY            0
// Pin che legge la presenza dell'USB tramite un partitore da VBUS (vedi README). -1 = non montato:
// la presenza dell'USB viene stimata dalla tensione della batteria.
#define POWER_USB_SENSE_PIN          -1
// 1 = a batteria il coprocessore ULP misura la cella durante il deep sleep e risveglia il display
// entro ~2 s da quando si collega il cavo (serve il core esp32 3.x; ignorato con il partitore)
#define POWER_ULP_PLUG_WAKE          1
// 1 = riconosce il cavo anche dalle linee dati USB (PC, o caricatore con D+ e D- uniti):
// serve soprattutto a cella carica, quando la tensione quasi non cambia (core esp32 3.x)
#define POWER_USB_DATA_DETECT        1
// Ogni quanto si risveglia a batteria per aggiornare i dati (la stazione pubblica ogni ~10 min)
#define BATTERY_WAKE_INTERVAL_MIN    10
// A batteria riusa l'indirizzo dato dal DHCP (rinnovato ogni BATTERY_IP_CACHE_HOURS ore)
#define BATTERY_IP_CACHE             1
#define BATTERY_IP_CACHE_HOURS       4
// A batteria, con segnale forte (RSSI >= soglia), trasmette a potenza ridotta
#define BATTERY_LOW_TX_POWER         1
#define BATTERY_LOW_TX_RSSI_DBM      (-60)
// Di notte si aggiorna meno spesso (0 = disattivato). Fascia oraria [inizio, fine) in ora locale.
#define BATTERY_NIGHT_INTERVAL_MIN   30
#define BATTERY_NIGHT_START_HOUR     23
#define BATTERY_NIGHT_END_HOUR       6
// 1 = risvegli allineati all'orario di pubblicazione della stazione (dati sempre freschi)
#define BATTERY_SYNC_TO_STATION      1
// Dopo un tasto il display resta sveglio e navigabile per questo tempo, poi torna a dormire
#define BATTERY_INTERACTIVE_SEC      60
// Durata della finestra OTA (tasto premuto 5 s o comando MQTT "ota")
#define OTA_WINDOW_MIN               10
// Soglie batteria (tensione misurata a riposo, cella Li-ion 18650)
#define BATT_LOW_PCT                 20     // sotto questa soglia i risvegli si diradano (x2)
#define BATT_ALERT_PCT               10     // avviso "Batteria scarica" nell'header
#define BATT_CRITICAL_MV             3300   // sotto: schermata "Batteria esaurita" e niente Wi-Fi
#define BATT_CRITICAL_CHECK_MIN      60     // controllo periodico mentre la batteria e' esaurita
// Taratura della lettura: rapporto del partitore sulla scheda (1:3) e correzione fine
// (es. multimetro 3.95 V e display 3.91 V -> 3.95 / 3.91 = 1.010)
#define BATT_DIVIDER_RATIO           3.0f
#define BATT_CALIBRATION             1.000f
// Sotto carica la tensione letta e' piu' alta di quella vera della cella. Il display misura la
// differenza quando si collega il cavo; questo valore (mV) vale finche' non l'ha misurata.
#define BATT_CHARGE_OFFSET_MV        180
// Velocita' massima con cui puo' salire la percentuale in carica (%/ora)
#define BATT_CHARGE_MAX_PCT_H        50.0f
// Stima dell'autonomia: capacita' della cella e correnti medie (da aggiornare se le misuri)
#define BATT_CAPACITY_MAH            3000
#define POWER_SLEEP_CURRENT_UA       500    // Scheda in deep sleep (da misurare con un multimetro)
#define POWER_AWAKE_CURRENT_MA       90     // Durante un risveglio con Wi-Fi attivo
#define POWER_CONTINUOUS_CURRENT_MA  38     // Sempre acceso (CPU 80 MHz, modem sleep)

// ----------------------------------------------------------------------------
// Frecce di tendenza (pagina meteo)
// ----------------------------------------------------------------------------
// Temperatura: variazione nell'ultima ora, in °C/h. Stabile sotto la prima soglia,
// freccia singola fino alla seconda, doppia oltre.
#define TREND_TEMP_STEADY_C_H        0.5f
#define TREND_TEMP_FAST_C_H          2.0f
// Pressione: variazione nelle ultime 3 ore (tendenza barometrica), in hPa/3h
#define TREND_PRESS_STEADY_HPA       1.0f
#define TREND_PRESS_FAST_HPA         3.6f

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

#define BATT_ADC_PIN    4       // BAT_ADC: batteria tramite il partitore 1:3 gia' presente sulla scheda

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
  bool     veryLongFired  = false;   // Pressione di 5 s (finestra OTA)
  bool     ignoreRelease  = false;   // Pressione che ha risvegliato il display: gia' gestita
  uint32_t lastDebounceMs = 0;
  uint32_t pressStartMs   = 0;

  // Costruttore esplicito: il core esp32 2.x (C++11) non accetta l'inizializzazione aggregata
  // di una struct con valori di default
  ButtonTracker(uint8_t p) : pin(p) {}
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

// ----------------------------------------------------------------------------
// Alimentazione: sorgente, modalita' di funzionamento e stato della batteria
// ----------------------------------------------------------------------------
enum PowerSource : uint8_t {
  PSRC_UNKNOWN = 0,     // Avvio a freddo senza pin di rilevamento: ancora da capire
  PSRC_USB,             // USB collegata con batteria (in carica o carica)
  PSRC_USB_NO_BATT,     // USB collegata senza batteria
  PSRC_BATTERY          // Solo batteria
};

enum RunMode : uint8_t {
  RUN_CONTINUOUS = 0,   // Sempre acceso (comportamento storico)
  RUN_ECO               // Risparmio energetico: deep sleep tra i risvegli
};

struct PowerState {
  uint16_t mv              = 0;     // Tensione batteria filtrata (mV)
  uint8_t  pct             = 0;     // Carica stimata (%)
  uint8_t  source          = PSRC_UNKNOWN;
  uint8_t  runMode         = RUN_CONTINUOUS;
  bool     critical        = false; // Batteria esaurita: niente Wi-Fi, solo schermata di avviso
  uint32_t lastSampleMs    = 0;
  // Storico per stimare l'USB senza pin dedicato (campioni ogni 10 s e ogni 20 min)
  uint16_t shortRing[12]   = {0};
  uint8_t  shortCount      = 0;
  uint8_t  shortIdx        = 0;
  uint8_t  riseStreak      = 0;
  uint8_t  absentStreak    = 0;     // Letture consecutive "senza cella"
  uint8_t  presentStreak   = 0;     // Letture consecutive stabili (cella presente)
  uint16_t rippleMv        = 0;     // Ultima escursione rapida misurata
  uint16_t lastRawMv       = 0;
  // Campioni rapidi (0,5 s) per vedere subito il gradino di tensione del cavo
  uint16_t fastRing[12]    = {0};
  uint8_t  fastCount       = 0;
  uint32_t lastFastMs      = 0;
  uint16_t plugBaseMv      = 0;     // Tensione subito prima di collegare il cavo (0 = ignota)
  int8_t   dataLines       = -1;    // Cavo visto dalle linee dati: 1 = si', 0 = appena tolto, -1 = non si sa
  uint8_t  dropStreak      = 0;
  uint16_t longRing[18]    = {0};
  uint8_t  longCount       = 0;
  uint32_t lastLongMs      = 0;
  uint32_t fullSinceMs     = 0;     // Fine carica (0 = in corso)
  bool     statusDirty     = true;  // Stato da ripubblicare su MQTT
};

// Stato della stima di carica (vedi socOnPlug, socCharging, socOnBattery)
struct SocState {
  float    soc;           // Carica stimata (0..100)
  uint8_t  valid;
  uint8_t  provisional;   // Stimata senza sapere se il cavo era collegato
  uint8_t  full;          // Carica terminata
  uint16_t offsetMv;      // Tensione in piu' dovuta alla corrente di carica, in questa sessione
  uint16_t learnedMv;     // Stesso valore misurato nelle cariche precedenti (0 = mai)
  uint16_t plateauMv;     // Massimo raggiunto a tensione costante: se poi cala, la carica e' finita
  float    dropSec;       // Da quanto la tensione e' sotto il plateau
  float    restSec;       // Tempo passato a batteria
};

// Dati conservati nella RTC memory: sopravvivono al deep sleep e ai riavvii software
// (non allo spegnimento). Servono a ridisegnare subito l'ultima schermata al risveglio.
#define RTC_STATE_MAGIC      0x57445305UL
#define TREND_SAMPLES        24     // Un campione per messaggio meteo (~10 min): circa 4 ore
#define RTC_WEATHER_MAX      512
#define RTC_DIAG_MAX         1600

// Campione dello storico per le frecce di tendenza (valori x10, INT16_MIN = non valido)
struct TrendSample {
  uint32_t epoch;
  int16_t  temp10;
  int16_t  press10;   // hPa x10 - 10000 (sta in un int16)
};

struct RtcState {
  uint32_t magic;
  uint32_t size;
  uint32_t wakeCount;            // Risvegli dal deep sleep
  uint16_t wakesSinceFullInit;   // Risvegli dall'ultima inizializzazione completa del pannello
  uint16_t refBattMv;            // Tensione a radio spenta prima del sonno (rileva la carica)
  uint8_t  powerSource;
  uint8_t  runMode;
  uint8_t  displayReady;         // Il pannello mostra un'immagine valida
  uint8_t  wifiValid;
  uint8_t  wifiChannel;
  uint8_t  wifiBssid[6];
  uint8_t  wifiFailStreak;       // Risvegli consecutivi senza Wi-Fi
  uint8_t  hasPrevRain;
  uint32_t lastNtpEpoch;
  uint32_t lastSleepSec;
  // Ultimo messaggio meteo
  uint32_t weatherHash;
  uint32_t weatherChangeEpoch;   // Quando il dato e' cambiato l'ultima volta (UTC, 0 = ignoto)
  uint32_t prevRainEpoch;
  char     rainTitle[28];
  uint16_t weatherLen;
  uint8_t  weatherPayload[RTC_WEATHER_MAX];
  // Ultimo report diagnostico
  uint32_t diagHash;
  uint32_t diagRxEpoch;
  uint16_t diagLen;
  uint8_t  diagPayload[RTC_DIAG_MAX];
  // Storico per le frecce di tendenza (anello)
  TrendSample trend[TREND_SAMPLES];
  uint8_t  trendCount;
  uint8_t  trendHead;            // Indice del prossimo campione da scrivere
  // Sessione a batteria (stima dell'autonomia)
  uint8_t  battStartPct;
  uint32_t battStartEpoch;       // Inizio della misura del consumo (0 = non ancora)
  uint32_t battEnterEpoch;       // Passaggio a batteria (0 = non a batteria)
  uint16_t ecoAwakeMsAvg;        // Durata media di un risveglio
  uint16_t ecoSleepSecAvg;       // Durata media di un sonno
  // Indirizzo ottenuto dal DHCP, riusato ai risvegli a batteria (niente DHCP: ~0,5-2 s in meno)
  uint8_t  ipCacheValid;
  uint8_t  ipAddr[4], ipGw[4], ipMask[4], ipDns[4];
  uint32_t ipCacheEpoch;         // Ultimo DHCP completo (UTC)
  // Percentuale di carica e sorveglianza del cavo durante il sonno
  SocState soc;
  uint32_t socEpoch;             // Ultimo aggiornamento della stima (orologio interno)
  uint8_t  ulpArmed;             // L'ULP sorvegliava la cella durante l'ultimo sonno
  uint8_t  ulpFalseWakes;        // Risvegli dell'ULP non confermati, consecutivi
  int8_t   lastRssi;             // RSSI dell'ultima connessione (0 = ignoto): decide la potenza TX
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

RTC_NOINIT_ATTR RtcState rtcState;
PowerState power;

esp_reset_reason_t       g_resetReason   = ESP_RST_UNKNOWN;
esp_sleep_wakeup_cause_t g_wakeCause     = ESP_SLEEP_WAKEUP_UNDEFINED;
bool     g_fromDeepSleep         = false;
uint16_t g_bootRestMv            = 0;
uint32_t g_learnUntilMs          = 0;      // Fine dell'osservazione all'avvio a freddo (0 = nessuna)      // Tensione a riposo misurata all'avvio, radio spenta
uint32_t g_lastSocMs             = 0;
bool     g_interactive           = false;  // Risveglio/uso con i tasti: il display resta sveglio
uint32_t g_lastUserActivityMs    = 0;
uint32_t g_wakeStartMs           = 0;
bool     g_usingCachedIp         = false;  // Connessione con l'indirizzo del DHCP memorizzato
bool     g_lowTxPower            = false;  // Potenza di trasmissione ridotta in questo risveglio
bool     g_wifiFastAttempt       = false;  // Connessione rapida (canale e BSSID memorizzati)
bool     g_ntpStartedThisBoot    = false;
bool     g_firstWeatherSinceConn = true;   // Il primo messaggio dopo la connessione e' "retained"
bool     g_firstDiagSinceConn    = true;
bool     g_rxWeatherThisWake     = false;
bool     g_rxDiagThisWake        = false;
uint32_t g_mqttSubscribedMs      = 0;
bool     g_cmdClearPending       = false;  // Comando MQTT eseguito: da cancellare (retained vuoto)
uint32_t g_lastStatusPublishMs   = 0;
bool     g_otaWindowActive       = false;
uint8_t  g_holdHintSec           = 0;      // Secondi di pressione mostrati verso la finestra OTA (0 = nessuno)
const uint32_t OTA_HOLD_MS        = 5000UL; // Pressione che apre la finestra OTA
uint32_t g_chargeSplashUntilMs   = 0;      // Schermata "In carica" visibile fino a (0 = chiusa)
const uint32_t CHARGE_SPLASH_MS     = 6000UL;
const uint32_t CHARGE_ANIM_FRAME_MS = 1000UL;  // Il pannello in Low Power Mode si aggiorna a 1 Hz
uint32_t g_otaWindowUntilMs      = 0;

const uint32_t BATT_SAMPLE_INTERVAL_MS   = 10UL * 1000UL;
const uint32_t BATT_FAST_SAMPLE_MS       = 500UL;  // Ricerca del gradino di tensione del cavo
const uint32_t BATT_LONG_SAMPLE_MS       = 10UL * 60UL * 1000UL;
const uint32_t BATT_LEARN_MS             = 3UL * 60UL * 1000UL;  // Avvio a freddo: osservazione prima del risparmio
const uint32_t BATT_MEASURE_DELAY_SEC    = 2UL * 3600UL;  // La misura del consumo parte dopo l'assestamento della cella
const uint16_t BATT_ABSENT_MV            = 2500;  // Sotto: nessuna batteria inserita
// Senza cella il caricatore lascia la linea della batteria "scoperta": la tensione letta
// oscilla di centinaia di mV in pochi ms o salta tra una lettura e l'altra.
// Una cella vera, anche durante i picchi della radio, resta entro poche decine di mV.
const uint16_t BATT_ABSENT_RIPPLE_MV     = 250;   // Escursione in ~15 ms oltre cui la cella manca
const uint16_t BATT_ABSENT_JUMP_MV       = 300;   // Salto tra due letture (10 s) oltre cui la cella manca
const uint16_t BATT_USB_HOLD_MV          = 4180;  // Sopra: il caricatore tiene la cella a 4.2 V
const uint16_t BATT_CHARGE_RISE_MV       = 25;    // Aumento a riposo tra due risvegli = in carica
const uint16_t BATT_RELAX_MARGIN_MV      = 20;    // Recupero della cella dopo un periodo sotto carico
const uint16_t BATT_UNPLUG_DROP_MV       = 40;    // Calo in 2 minuti = USB scollegata
const uint16_t BATT_STEP_UP_MV           = 45;    // Gradino in salita = cavo collegato (meno, vicino a 4.2 V)
const uint16_t BATT_STEP_UP_MIN_MV       = 30;
const uint16_t BATT_STEP_DOWN_MV         = 35;    // Gradino in discesa = cavo scollegato
const uint16_t BATT_FAST_SPREAD_MV       = 40;    // Campioni piu' dispersi di cosi' = disturbo, non un gradino
const uint16_t BATT_CV_MV                = 4160;  // Da qui il caricatore tiene la tensione costante
const uint16_t BATT_LOAD_COMP_MV         = 8;     // Calo della cella con il display acceso a batteria
const uint32_t BATT_FULL_SETTLE_MS       = 2UL * 3600UL * 1000UL;  // Assestamento della cella a fine carica
const uint16_t BATT_SLOW_DECLINE_MV      = 15;    // Calo costante in 3 ore = a batteria
const uint16_t BATT_HOUR_DECLINE_MV      = 20;    // Calo costante in 1 ora = a batteria
const uint32_t ECO_MAX_AWAKE_MS          = 15000UL;  // Risveglio senza tasti: tempo massimo acceso
const uint32_t ECO_RETAINED_WAIT_MS      = 1500UL;   // Attesa dei messaggi retained dopo la subscribe
const uint32_t ECO_WIFI_RETRY_MS         = 5000UL;
const uint32_t ECO_NTP_RESYNC_SEC        = 3600UL;
const uint32_t ECO_SYNC_MARGIN_SEC       = 40UL;     // Ritardo rispetto alla pubblicazione della stazione
const uint16_t ECO_FULL_DISPLAY_INIT_WAKES = 144;    // Reinizializzazione completa del pannello (~1 giorno)
const uint32_t STATUS_PUBLISH_INTERVAL_MS = 5UL * 60UL * 1000UL;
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
  if (power.source == PSRC_BATTERY && power.pct <= BATT_ALERT_PCT) {
    snprintf(outMsg, outLen, "Batteria scarica");
    return true;
  }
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

// Formatta un istante UTC in ora locale "gg/mm hh:mm"
void formatEpochShort(uint32_t epoch, char* out, size_t len) {
  time_t t = (time_t)epoch;
  struct tm ti;
  localtime_r(&t, &ti);
  snprintf(out, len, "%02d/%02d %02d:%02d", ti.tm_mday, ti.tm_mon + 1, ti.tm_hour, ti.tm_min);
}

// Hash FNV-1a: riconosce un messaggio "retained" gia' visto prima del sonno
uint32_t fnv1aHash(const uint8_t* data, size_t len) {
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < len; i++) {
    h ^= data[i];
    h *= 16777619UL;
  }
  return h;
}

// ============================================================================
// 6b. BATTERIA: LETTURA, PERCENTUALE, STATO RTC
// ============================================================================
bool rtcStateValid() {
  return rtcState.magic == RTC_STATE_MAGIC && rtcState.size == sizeof(RtcState);
}

void initRtcState() {
  // Allo spegnimento la RTC memory contiene valori casuali: si azzera sempre dopo un power-on
  bool powerOn = (g_resetReason == ESP_RST_POWERON || g_resetReason == ESP_RST_BROWNOUT);
  if (powerOn || !rtcStateValid()) {
    memset(&rtcState, 0, sizeof(rtcState));
    rtcState.magic = RTC_STATE_MAGIC;
    rtcState.size  = sizeof(RtcState);
  }
  if (rtcState.weatherLen > RTC_WEATHER_MAX) rtcState.weatherLen = 0;
  if (rtcState.diagLen > RTC_DIAG_MAX)       rtcState.diagLen = 0;
  rtcState.rainTitle[sizeof(rtcState.rainTitle) - 1] = '\0';
}

// Una lettura: media di 8 campioni calibrati, convertita alla tensione della cella
uint16_t readBatteryOnce() {
  uint32_t acc = 0;
  for (uint8_t i = 0; i < 8; i++) {
    acc += analogReadMilliVolts(BATT_ADC_PIN);
  }
  float mv = ((float)acc / 8.0f) * BATT_DIVIDER_RATIO * BATT_CALIBRATION;
  if (mv < 0.0f) mv = 0.0f;
  if (mv > 6000.0f) mv = 6000.0f;
  return (uint16_t)lroundf(mv);
}

// Mediana di 9 letture distanziate: scarta i picchi di assorbimento della radio Wi-Fi
uint16_t readBatteryMv() {
  uint16_t v[9];
  for (uint8_t i = 0; i < 9; i++) {
    v[i] = readBatteryOnce();
    delayMicroseconds(400);
  }
  for (uint8_t i = 1; i < 9; i++) {
    uint16_t key = v[i];
    int8_t j = i - 1;
    while (j >= 0 && v[j] > key) { v[j + 1] = v[j]; j--; }
    v[j + 1] = key;
  }
  return v[4];
}

// Escursione (max - min) di 80 letture singole in ~15 ms, riportata alla tensione della cella
uint16_t measureBatteryRipple() {
  uint32_t mn = UINT32_MAX, mx = 0;
  for (uint8_t i = 0; i < 80; i++) {
    uint32_t v = analogReadMilliVolts(BATT_ADC_PIN);
    if (v < mn) mn = v;
    if (v > mx) mx = v;
    delayMicroseconds(150);
  }
  float r = (float)(mx - mn) * BATT_DIVIDER_RATIO * BATT_CALIBRATION;
  return (uint16_t)(r > 6000.0f ? 6000.0f : r);
}

// [SOC-BEGIN] Stima della carica: funzioni senza accesso all'hardware
// Tensione a riposo di una 18650 NMC/NCA -> carica: media delle curve a circuito aperto pubblicate
// per LG M50 (Chen 2020) e per una cella NCA (Kim 2011), con 0% a 3,30 V (dove il firmware si
// ferma) e 100% a 4,18 V. Un punto ogni 5%.
float batteryPctFromRestMv(float mv) {
  static const uint16_t MV[21] = { 3300, 3389, 3441, 3485, 3531, 3578, 3618, 3654, 3690, 3727, 3766,
                                   3803, 3842, 3894, 3940, 3983, 4025, 4061, 4090, 4123, 4180 };
  if (mv <= MV[0])  return 0.0f;
  if (mv >= MV[20]) return 100.0f;
  uint8_t i = 1;
  while (mv > MV[i]) i++;
  return 5.0f * ((i - 1) + (mv - MV[i - 1]) / (float)(MV[i] - MV[i - 1]));
}

// Cavo collegato. baseMv = tensione subito prima (0 = non si conosce, es. accensione con il cavo).
void socOnPlug(SocState& st, uint16_t baseMv, uint16_t mv) {
  st.full = 0;
  st.plateauMv = 0;
  st.dropSec = 0.0f;
  uint16_t known = st.learnedMv ? st.learnedMv : BATT_CHARGE_OFFSET_MV;
  if (baseMv > 0 && mv > baseMv) {
    uint16_t step = mv - baseMv;
    if (step < 20)  step = 20;
    if (step > 350) step = 350;
    st.offsetMv = step;
    // Vicino a 4,2 V il caricatore limita gia' la corrente: il gradino non e' rappresentativo
    if (mv < BATT_CV_MV) st.learnedMv = st.learnedMv ? (uint16_t)((st.learnedMv + step) / 2) : step;
    if (!st.valid) st.soc = batteryPctFromRestMv(baseMv);
  } else {
    st.offsetMv = known;
    // Senza un valore di partenza affidabile: a tensione costante la cella e' quasi carica
    if (!st.valid || st.provisional) st.soc = (mv >= BATT_CV_MV) ? 90.0f : batteryPctFromRestMv((float)mv - known);
  }
  st.valid = 1;
  st.provisional = 0;
}

// In carica: la percentuale puo' solo salire, a una velocita' compatibile con il caricatore
void socCharging(SocState& st, uint16_t mv, float dtSec) {
  if (st.full) {
    st.soc += 0.1f * dtSec;                       // Fine carica: raggiunge il 100% senza salti
    if (st.soc > 100.0f) st.soc = 100.0f;
    return;
  }
  float maxStep = BATT_CHARGE_MAX_PCT_H * dtSec / 3600.0f;
  float up = 0.0f;
  if (mv < BATT_CV_MV && st.plateauMv == 0) {
    up = batteryPctFromRestMv((float)mv - st.offsetMv) - st.soc;   // Corrente costante
  } else {
    // Tensione costante: non dice piu' nulla, la corrente cala in modo esponenziale (~45 min)
    up = (100.0f - st.soc) * dtSec / 2700.0f;
    if (mv > st.plateauMv) st.plateauMv = mv;
    // Il caricatore ha smesso: la cella si assesta poco sotto il plateau
    st.dropSec = (mv + 10 <= st.plateauMv) ? st.dropSec + dtSec : 0.0f;
    if (st.dropSec >= 60.0f || st.soc >= 98.9f) st.full = 1;
  }
  if (up > maxStep) up = maxStep;
  if (up > 0.0f) st.soc += up;
  if (st.soc > 99.0f) st.soc = 99.0f;             // Il 100% compare solo a carica finita
}

// A batteria. restMv = tensione della cella senza carico. Appena staccato il cavo la tensione e'
// ancora gonfia: la percentuale resta ferma e segue la curva man mano che la cella si assesta.
void socOnBattery(SocState& st, uint16_t restMv, float dtSec) {
  float target = batteryPctFromRestMv(restMv);
  if (!st.valid) {
    st.soc = target;
    st.valid = 1;
    st.restSec = 0.0f;
    return;
  }
  st.full = 0;
  st.restSec += dtSec;
  float diff = target - st.soc;
  float rate = 4.0f * fabsf(diff);                // %/ora: recupera un quarto d'ora di differenza...
  if (rate < 10.0f) rate = 10.0f;                 // ...ma almeno 10 punti l'ora
  float maxStep = rate * dtSec / 3600.0f;
  if (diff < 0.0f) {
    st.soc += (-diff < maxStep) ? diff : -maxStep;
  } else if (diff > 2.0f && st.restSec > 2700.0f) {
    st.soc += (diff < maxStep) ? diff : maxStep;  // Era sottostimata: corregge solo a cella assestata
  }
}

// Gradino di tensione: +1 = in salita (cavo collegato), -1 = in discesa (scollegato), 0 = nessuno.
// v = ultimi n campioni dal piu' vecchio; gli ultimi 3 devono concordare e superare la mediana
// degli altri. baseMv riceve quella mediana.
int8_t detectVoltageStep(const uint16_t* v, uint8_t n, uint16_t* baseMv) {
  if (n < 6 || n > 12) return 0;
  uint16_t old[9];
  uint8_t m = n - 3;
  for (uint8_t i = 0; i < m; i++) {
    int8_t j = i - 1;
    while (j >= 0 && old[j] > v[i]) { old[j + 1] = old[j]; j--; }
    old[j + 1] = v[i];
  }
  uint16_t base = old[m / 2];
  uint16_t lo = v[m], hi = v[m];
  for (uint8_t i = m + 1; i < n; i++) {
    if (v[i] < lo) lo = v[i];
    if (v[i] > hi) hi = v[i];
  }
  *baseMv = base;
  if (hi - lo > BATT_FAST_SPREAD_MV) return 0;
  if (lo >= base + plugStepMv(base)) return 1;
  if (hi + BATT_STEP_DOWN_MV <= base) return -1;
  return 0;
}

// Vicino a 4,2 V il caricatore non puo' alzare molto la tensione: la soglia si riduce
uint16_t plugStepMv(uint16_t restMv) {
  int32_t t = (4200 - (int32_t)restMv) * 6 / 10;
  if (t > BATT_STEP_UP_MV)     t = BATT_STEP_UP_MV;
  if (t < BATT_STEP_UP_MIN_MV) t = BATT_STEP_UP_MIN_MV;
  return (uint16_t)t;
}
// [SOC-END]

// Aggiorna la stima con il tempo trascorso; restituisce true se cambia il numero mostrato
bool updateSoc(uint16_t restMv, float dtSec) {
  SocState& st = rtcState.soc;
  if (power.source == PSRC_USB) {
    if (!st.valid || st.offsetMv == 0) socOnPlug(st, 0, power.mv);
    socCharging(st, power.mv, dtSec);
  } else if (power.source == PSRC_BATTERY) {
    socOnBattery(st, restMv, dtSec);
    st.provisional = 0;
    st.offsetMv = 0;
  } else if (power.source == PSRC_UNKNOWN && (!st.valid || st.provisional)) {
    st.soc = batteryPctFromRestMv(restMv);        // Provvisoria finche' non si capisce l'alimentazione
    st.valid = 1;
    st.provisional = 1;
  }
  rtcState.socEpoch = (uint32_t)time(nullptr);
  uint8_t pct = (uint8_t)lroundf(st.soc);
  bool changed = (pct != power.pct);
  power.pct = pct;
  return changed;
}

bool batteryPresent()  { return power.source != PSRC_USB_NO_BATT && power.mv >= BATT_ABSENT_MV; }
// In carica: USB collegata, cella presente e non ancora piena
bool isCharging() {
  return power.source == PSRC_USB && batteryPresent() && !rtcState.soc.full;
}

bool chargeSplashActive() {
  return g_chargeSplashUntilMs != 0;
}

// Fotogramma dell'animazione di carica (0..3): il riempimento sale dal livello attuale al pieno
uint8_t chargeAnimPhase() {
  return (uint8_t)((millis() / CHARGE_ANIM_FRAME_MS) % 4);
}

// Larghezza animata del riempimento: livello reale -> pieno in 4 fotogrammi
int16_t chargeAnimFill(int16_t baseW, int16_t fullW) {
  if (baseW >= fullW) return fullW;
  return (int16_t)(baseW + ((int32_t)(fullW - baseW) * chargeAnimPhase()) / 3);
}

bool batteryLooksAbsent(uint16_t mv, uint16_t ripple) {
  return mv < BATT_ABSENT_MV || ripple >= BATT_ABSENT_RIPPLE_MV;
}
bool onExternalPower() { return power.source == PSRC_USB || power.source == PSRC_USB_NO_BATT; }

const char* powerSourceText() {
  switch (power.source) {
    case PSRC_USB:         return rtcState.soc.full ? "USB (carica)" : "USB (in carica)";
    case PSRC_USB_NO_BATT: return "USB (batteria non rilevata)";
    case PSRC_BATTERY:     return "batteria";
    default:               return "da rilevare";
  }
}

const char* powerSourceKey() {
  switch (power.source) {
    case PSRC_USB:         return "usb";
    case PSRC_USB_NO_BATT: return "usb_no_battery";
    case PSRC_BATTERY:     return "battery";
    default:               return "unknown";
  }
}

bool usbSensePresent() {
#if POWER_USB_SENSE_PIN >= 0
  return digitalRead(POWER_USB_SENSE_PIN) == HIGH;
#else
  return false;
#endif
}

#define ULP_PLUG_WAKE   (POWER_ULP_PLUG_WAKE && POWER_USB_SENSE_PIN < 0 && ESP_ARDUINO_VERSION_MAJOR >= 3)
#define USB_DATA_DETECT (POWER_USB_DATA_DETECT && POWER_USB_SENSE_PIN < 0 && ESP_ARDUINO_VERSION_MAJOR >= 3 && ARDUINO_USB_MODE)

#if ULP_PLUG_WAKE
// ---------------------------------------------------------------------------
// Sorveglianza del cavo durante il deep sleep (coprocessore ULP)
// Ogni 0,5 s l'ULP somma 8 letture della cella e le confronta con un riferimento che segue le
// variazioni lente. Tre misure di fila oltre la soglia = cavo collegato: risveglia il display.
// Le variabili stanno in coda ai 512 byte di RTC memory riservati all'ULP.
// ---------------------------------------------------------------------------
enum UlpVar : uint8_t { ULP_BASE = 0, ULP_THR, ULP_STREAK, ULP_LAST, ULP_DRIFT, ULP_VAR_COUNT };
const uint32_t ULP_VARS = 120;                    // Parola RTC della prima variabile (128 riservate)

uint16_t ulpVar(uint8_t v) { return (uint16_t)(RTC_SLOW_MEM[ULP_VARS + v] & 0xFFFF); }

bool startUlpPlugMonitor(uint16_t restMv) {
  if (rtcState.ulpFalseWakes >= 5) return false;  // Troppi falsi allarmi: restano i risvegli a tempo

  // Unita' dell'ULP (somma di 8 letture grezze) per millivolt di cella
  uint32_t raw = 0;
  for (uint8_t i = 0; i < 32; i++) raw += analogRead(BATT_ADC_PIN);
  if (restMv < BATT_ABSENT_MV || raw == 0) return false;
  float unitsPerMv = (raw / 4.0f) / restMv;
  uint16_t thrMv = power.critical ? 20 : plugStepMv(restMv);
  thrMv += 15 * rtcState.ulpFalseWakes;

  // L'ADC passa dal driver Arduino all'ULP
  if (!perimanClearPinBus(BATT_ADC_PIN)) return false;
  ulp_adc_cfg_t cfg = {};
  cfg.adc_n    = ADC_UNIT_1;
  cfg.channel  = ADC_CHANNEL_3;                   // GPIO 4
  cfg.atten    = ADC_ATTEN_DB_12;
  cfg.width    = ADC_BITWIDTH_12;
  cfg.ulp_mode = ADC_ULP_MODE_FSM;
  if (ulp_adc_init(&cfg) != ESP_OK) {
    Serial.println("[PWR] ULP: ADC non disponibile");
    return false;
  }

  enum { L_RUN = 1, L_CALM, L_DOWN, L_SAVE, L_EXIT };
  const ulp_insn_t program[] = {
    I_MOVI(R3, ULP_VARS),
    I_MOVI(R0, 0),
    I_ADC(R1, 0, ADC_CHANNEL_3), I_ADDR(R0, R0, R1),
    I_ADC(R1, 0, ADC_CHANNEL_3), I_ADDR(R0, R0, R1),
    I_ADC(R1, 0, ADC_CHANNEL_3), I_ADDR(R0, R0, R1),
    I_ADC(R1, 0, ADC_CHANNEL_3), I_ADDR(R0, R0, R1),
    I_ADC(R1, 0, ADC_CHANNEL_3), I_ADDR(R0, R0, R1),
    I_ADC(R1, 0, ADC_CHANNEL_3), I_ADDR(R0, R0, R1),
    I_ADC(R1, 0, ADC_CHANNEL_3), I_ADDR(R0, R0, R1),
    I_ADC(R1, 0, ADC_CHANNEL_3), I_ADDR(R0, R0, R1),
    I_ST(R0, R3, ULP_LAST),
    I_LD(R1, R3, ULP_BASE),
    I_ADDI(R2, R1, 0),
    M_BXZ(L_SAVE),                                // Prima misura: diventa il riferimento
    I_LD(R2, R3, ULP_THR),
    I_ADDR(R2, R1, R2),
    I_SUBR(R2, R0, R2),
    M_BXF(L_CALM),                                // misura < riferimento + soglia
    I_LD(R2, R3, ULP_STREAK),
    I_ADDI(R2, R2, 1),
    I_ST(R2, R3, ULP_STREAK),
    I_SUBI(R2, R2, 3),
    M_BXF(L_EXIT),
    I_RD_REG(RTC_CNTL_LOW_POWER_ST_REG, RTC_CNTL_RDY_FOR_WAKEUP_S, RTC_CNTL_RDY_FOR_WAKEUP_S),
    I_ANDI(R0, R0, 1),
    M_BXZ(L_EXIT),                                // Non ancora addormentato: riprova al giro dopo
    I_WAKE(),
    I_END(),
    I_HALT(),
    M_LABEL(L_CALM),
    I_MOVI(R2, 0),
    I_ST(R2, R3, ULP_STREAK),
    I_LD(R2, R3, ULP_DRIFT),                      // Il riferimento insegue la misura a piccoli passi
    I_SUBR(R0, R0, R1),
    M_BXZ(L_EXIT),
    M_BXF(L_DOWN),
    I_ADDR(R0, R1, R2),
    M_BX(L_SAVE),
    M_LABEL(L_DOWN),
    I_SUBR(R0, R1, R2),
    M_LABEL(L_SAVE),
    I_ST(R0, R3, ULP_BASE),
    M_LABEL(L_EXIT),
    I_HALT()
  };
  for (uint8_t i = 0; i < ULP_VAR_COUNT; i++) RTC_SLOW_MEM[ULP_VARS + i] = 0;
  RTC_SLOW_MEM[ULP_VARS + ULP_THR]   = (uint32_t)lroundf(thrMv * unitsPerMv);
  RTC_SLOW_MEM[ULP_VARS + ULP_DRIFT] = power.critical ? 0 : 1;   // Cella scarica: la carica parte piano
  size_t size = sizeof(program) / sizeof(program[0]);
  if (ulp_process_macros_and_load(0, program, &size) != ESP_OK || size > ULP_VARS) return false;
  ulp_set_wakeup_period(0, 500000);
  if (ulp_run(0) != ESP_OK) return false;
  return esp_sleep_enable_ulp_wakeup() == ESP_OK;
}
#endif

#if USB_DATA_DETECT
// Caricatore da muro: unisce D+ (GPIO 20) e D- (GPIO 19). Si pilota D+ e si guarda se D- lo segue
// a entrambi i livelli. Dura ~0,3 ms e si fa solo quando nessun PC sta usando la porta.
bool usbDataLinesShorted() {
  const uint32_t mux19 = REG_READ(IO_MUX_GPIO19_REG), mux20 = REG_READ(IO_MUX_GPIO20_REG);
  const bool pad = USB_SERIAL_JTAG.conf0.usb_pad_enable;
  USB_SERIAL_JTAG.conf0.usb_pad_enable = 0;
  gpio_set_direction(GPIO_NUM_19, GPIO_MODE_INPUT);
  gpio_set_pull_mode(GPIO_NUM_19, GPIO_PULLDOWN_ONLY);
  gpio_set_level(GPIO_NUM_20, 0);
  gpio_set_direction(GPIO_NUM_20, GPIO_MODE_OUTPUT);
  bool follows = true;
  for (uint8_t i = 0; i < 3 && follows; i++) {
    gpio_set_level(GPIO_NUM_20, 1);
    esp_rom_delay_us(50);
    follows = gpio_get_level(GPIO_NUM_19) == 1;
    gpio_set_level(GPIO_NUM_20, 0);
    esp_rom_delay_us(50);
    follows = follows && gpio_get_level(GPIO_NUM_19) == 0;
  }
  gpio_set_direction(GPIO_NUM_20, GPIO_MODE_DISABLE);
  gpio_set_direction(GPIO_NUM_19, GPIO_MODE_DISABLE);
  gpio_set_pull_mode(GPIO_NUM_19, GPIO_FLOATING);
  REG_WRITE(IO_MUX_GPIO19_REG, mux19);
  REG_WRITE(IO_MUX_GPIO20_REG, mux20);
  USB_SERIAL_JTAG.conf0.usb_pad_enable = pad;
  return follows;
}
#endif

// Cavo visto dalle linee dati (circa una volta al secondo): 1 = collegato, 0 = c'era e non c'e'
// piu', -1 = non si sa (caricatore o cavo senza linee dati). Il "non si sa" lascia decidere alla tensione.
int8_t pollUsbDataLines() {
#if USB_DATA_DETECT
  static uint32_t lastMs = 0;
  static uint8_t  hits = 0, misses = 0;
  static bool     wasPc = false;
  static uint16_t mvWhenSeen = 0;
  uint32_t now = millis();
  if (now < 1000UL || (uint32_t)(now - lastMs) < 1000UL) return power.dataLines;
  lastMs = now;
  bool pc = HWCDC::isPlugged();                   // Un PC invia un pacchetto SOF ogni millisecondo
  bool seen = pc || usbDataLinesShorted();
  if (seen) {
    misses = 0;
    wasPc = pc;
    mvWhenSeen = power.mv;
    if (hits < 2) hits++;
    if (hits >= 2) power.dataLines = 1;
  } else {
    hits = 0;
    if (misses < 255) misses++;
    if (power.dataLines == 1 && misses >= 2) {
      // Un PC in sospensione tace ma puo' continuare a caricare: serve anche un calo di tensione
      if (!wasPc || power.mv + 5 <= mvWhenSeen) power.dataLines = 0;
      else if (misses >= 10)                    power.dataLines = -1;
    }
  }
#endif
  return power.dataLines;
}

// Modalita' di funzionamento in base alla politica configurata e alla sorgente
uint8_t decideRunMode(uint8_t source) {
  if (POWER_MODE_POLICY == 1) return RUN_CONTINUOUS;
  if (POWER_MODE_POLICY == 2) return (source == PSRC_USB_NO_BATT) ? RUN_CONTINUOUS : RUN_ECO;
  return (source == PSRC_BATTERY) ? RUN_ECO : RUN_CONTINUOUS;
}

// Prima misura all'avvio, a radio spenta: decide sorgente e modalita' di funzionamento
void initPowerSource() {
  analogReadResolution(12);
  uint16_t mv = readBatteryMv();
  g_bootRestMv = mv;
  // Due misure dell'oscillazione: entrambe alte = nessuna cella nel portabatteria
  uint16_t r1 = measureBatteryRipple();
  delay(5);
  uint16_t r2 = measureBatteryRipple();
  power.rippleMv  = (r1 < r2) ? r1 : r2;
  power.lastRawMv = mv;
  bool noCell = batteryLooksAbsent(mv, power.rippleMv);
  power.mv  = mv;
  power.pct = 255;                                // Calcolata sotto, quando si conosce la sorgente

  uint8_t  src    = PSRC_UNKNOWN;
  uint16_t baseMv = 0;                            // Tensione prima del cavo, se si e' collegato nel sonno
#if POWER_USB_SENSE_PIN >= 0
  if (usbSensePresent()) src = noCell ? PSRC_USB_NO_BATT : PSRC_USB;
  else                   src = PSRC_BATTERY;
  if (g_fromDeepSleep && rtcState.refBattMv > BATT_ABSENT_MV) baseMv = rtcState.refBattMv;
#else
  bool rtcOk = rtcStateValid() && rtcState.powerSource != PSRC_UNKNOWN;
  if (noCell) {
    src = PSRC_USB_NO_BATT;                     // Senza batteria si e' accesi solo grazie all'USB
  } else if (g_fromDeepSleep && rtcOk) {
    // Riferimento = minima tensione a riposo dei risvegli precedenti: se sale, sta caricando
    // (con l'ULP di guardia un cavo collegato nel sonno e' gia' stato visto: soglia piu' prudente)
    uint16_t riseMv = BATT_CHARGE_RISE_MV + (rtcState.ulpArmed ? 15 : 0);
    bool rising = rtcState.refBattMv > 0 && mv >= rtcState.refBattMv + riseMv;
    if (rising) baseMv = rtcState.refBattMv;
#if ULP_PLUG_WAKE
    if (g_wakeCause == ESP_SLEEP_WAKEUP_ULP && ulpVar(ULP_LAST) > 0) {
      // Il riferimento dell'ULP e' nelle stesse unita' della sua ultima misura: ne ricava i millivolt
      uint16_t ulpBase = (uint16_t)((uint32_t)mv * ulpVar(ULP_BASE) / ulpVar(ULP_LAST));
      uint16_t ulpStep = (uint16_t)((uint32_t)mv * ulpVar(ULP_THR)  / ulpVar(ULP_LAST));
      bool confirmed = rtcState.refBattMv == 0 || mv + BATT_RELAX_MARGIN_MV >= rtcState.refBattMv + ulpStep / 2;
      Serial.printf("[PWR] Risveglio ULP: %u -> %u mV (%s)\n", ulpBase, mv, confirmed ? "cavo collegato" : "non confermato");
      rising = confirmed;
      if (confirmed) { baseMv = ulpBase; rtcState.ulpFalseWakes = 0; }
      else if (rtcState.ulpFalseWakes < 255) rtcState.ulpFalseWakes++;
    }
#endif
    // Appena scollegata, una cella carica resta sopra 4.18 V per un po': la soglia assoluta
    // vale solo se prima non si era gia' a batteria
    bool holding = (rtcState.powerSource != PSRC_BATTERY) && mv >= BATT_USB_HOLD_MV;
    src = (rising || holding) ? PSRC_USB : PSRC_BATTERY;
  } else if (mv >= BATT_USB_HOLD_MV) {
    src = PSRC_USB;                             // Il caricatore tiene la cella a fine carica
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
  } else if (g_resetReason == ESP_RST_USB) {
    src = PSRC_USB;                             // Riavvio dopo una programmazione via USB
#endif
  } else if (rtcOk) {
    src = rtcState.powerSource;                 // Riavvio software (es. dopo un OTA): come prima
  } else {
    src = PSRC_UNKNOWN;                         // Avvio a freddo: si osserva la tensione per 3 minuti,
    g_learnUntilMs = millis() + BATT_LEARN_MS;  // poi, senza segni di carica, si passa al risparmio
  }
#endif
  power.source  = src;
  power.runMode = decideRunMode(src);
  power.critical = (src == PSRC_BATTERY) && (mv < BATT_CRITICAL_MV);
  power.lastSampleMs = millis();

  // Percentuale: tempo passato dall'ultimo aggiornamento, mai piu' del sonno programmato
  // (l'orologio interno puo' fare un salto quando si sincronizza)
  uint32_t nowSec = (uint32_t)time(nullptr);
  float dt = (rtcState.socEpoch > 0 && nowSec > rtcState.socEpoch) ? (float)(nowSec - rtcState.socEpoch) : 0.0f;
  if (dt > rtcState.lastSleepSec + 60.0f) dt = rtcState.lastSleepSec + 60.0f;
  if (src == PSRC_USB && rtcState.powerSource != PSRC_USB) {
    power.plugBaseMv = baseMv;
    socOnPlug(rtcState.soc, baseMv, mv);
    dt = 0.0f;
  }
  updateSoc(mv, g_fromDeepSleep ? dt : 0.0f);
  if (power.pct > 100) power.pct = 0;             // Batteria assente e nessuna stima precedente
  g_lastSocMs = millis();
  updateBatterySession();
  Serial.printf("[PWR] Carica %.1f%% (gradino di carica %u mV%s)\n", rtcState.soc.soc,
                rtcState.soc.learnedMv ? rtcState.soc.learnedMv : BATT_CHARGE_OFFSET_MV,
                rtcState.soc.learnedMv ? "" : ", predefinito");
  Serial.printf("[PWR] Oscillazione lettura batteria: %u mV\n", power.rippleMv);
  Serial.printf("[PWR] Batteria %u mV (%u%%) | Alimentazione: %s | Modalita': %s\n",
                mv, power.pct, powerSourceText(), power.runMode == RUN_ECO ? "risparmio" : "continua");
}

// ---------------------------------------------------------------------------
// Stima dell'autonomia residua
// ---------------------------------------------------------------------------
// Tiene traccia dell'inizio del funzionamento a batteria (per misurare il consumo reale)
// La misura parte 2 ore dopo il passaggio a batteria: appena staccata dal caricatore la cella
// perde in fretta qualche decina di mV (assestamento), che falserebbe il consumo misurato.
void updateBatterySession() {
  if (power.source != PSRC_BATTERY) {
    rtcState.battEnterEpoch = 0;
    rtcState.battStartEpoch = 0;
    return;
  }
  time_t nowEpoch = 0;
  if (!isSystemTimeValid(nullptr, &nowEpoch)) return;
  if (rtcState.battEnterEpoch == 0) rtcState.battEnterEpoch = (uint32_t)nowEpoch;
  if (rtcState.battStartEpoch == 0 &&
      (uint32_t)nowEpoch >= rtcState.battEnterEpoch + BATT_MEASURE_DELAY_SEC) {
    rtcState.battStartEpoch = (uint32_t)nowEpoch;
    rtcState.battStartPct   = power.pct;
  }
}

// Ore di autonomia stimate (-1 = non disponibile). measured = true se calcolata dal calo reale
// della carica (almeno 12 ore e 5 punti percentuali a batteria), altrimenti dal modello di consumo.
int32_t estimateAutonomyHours(bool& measured) {
  measured = false;
  if (power.source != PSRC_BATTERY) return -1;   // In USB o alimentazione ancora da rilevare
  if (!batteryPresent()) return -1;

  time_t nowEpoch = 0;
  if (power.source == PSRC_BATTERY && rtcState.battStartEpoch > 0 &&
      isSystemTimeValid(nullptr, &nowEpoch) && (uint32_t)nowEpoch > rtcState.battStartEpoch) {
    float hours = ((uint32_t)nowEpoch - rtcState.battStartEpoch) / 3600.0f;
    int16_t drop = (int16_t)rtcState.battStartPct - (int16_t)power.pct;
    if (hours >= 12.0f && drop >= 5) {
      measured = true;
      float pctPerHour = drop / hours;
      return (int32_t)lroundf(power.pct / pctPerHour);
    }
  }

  // Modello: corrente media del ciclo risveglio/sonno (o consumo continuo)
  float avgMa;
  if (power.runMode == RUN_ECO) {
    float awakeS = (rtcState.ecoAwakeMsAvg  > 0 ? rtcState.ecoAwakeMsAvg  : 3000) / 1000.0f;
    float sleepS = (rtcState.ecoSleepSecAvg > 0 ? rtcState.ecoSleepSecAvg : (uint16_t)(BATTERY_WAKE_INTERVAL_MIN * 60));
    avgMa = (awakeS * POWER_AWAKE_CURRENT_MA + sleepS * (POWER_SLEEP_CURRENT_UA / 1000.0f)) / (awakeS + sleepS);
  } else {
    avgMa = POWER_CONTINUOUS_CURRENT_MA;
  }
  if (avgMa <= 0.01f) return -1;
  float remainingMah = (power.pct / 100.0f) * BATT_CAPACITY_MAH;
  return (int32_t)lroundf(remainingMah / avgMa);
}

// "~3 mesi" / "~12 g" / "~20 h"
void formatAutonomy(int32_t hours, char* out, size_t len) {
  if (hours < 0)              snprintf(out, len, "--");
  else if (hours < 48)        snprintf(out, len, "~%ld h", (long)hours);
  else if (hours < 60L * 24L) snprintf(out, len, "~%ld g", (long)((hours + 12) / 24));
  else                        snprintf(out, len, "~%ld mesi", (long)((hours + 360) / 720));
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
  // Anche con la finestra OTA aperta la radio resta accesa: Arduino IDE trova subito il display
  bool wantSleep = (POWER_WIFI_MODEM_SLEEP != 0) && !sysState.otaInProgress && !g_otaWindowActive;
  WiFi.setSleep(wantSleep);
}

// keepImage = true al risveglio dal deep sleep: niente reset ne' cancellazione del pannello,
// che durante il sonno ha continuato a mostrare l'ultima immagine (CS e RST tenuti alti).
void initDisplayHardware(bool keepImage) {
  if (RLCD_TE_PIN >= 0) pinMode(RLCD_TE_PIN, INPUT);
  SPI.begin(RLCD_SCK_PIN, -1, RLCD_MOSI_PIN, RLCD_CS_PIN);
  u8g2.setBusClock(20000000);
  if (keepImage) {
    u8x8_t* u8x8 = u8g2.getU8x8();
    u8x8_gpio_Init(u8x8);   // Solo direzione dei pin (RST resta alto)
    u8x8_cad_Init(u8x8);    // Solo inizializzazione del bus SPI
    rtcState.wakesSinceFullInit++;
  } else {
    u8g2.begin();
    rtcState.wakesSinceFullInit = 0;
  }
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

  char line[64];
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

// Fulmine (alimentazione USB) 9x15 px
void drawBolt(int16_t x, int16_t y) {
  u8g2.drawTriangle(x + 8, y,     x,     y + 9, x + 5, y + 9);
  u8g2.drawTriangle(x + 3, y + 6, x + 8, y + 6, x,     y + 15);
  u8g2.drawBox(x + 3, y + 6, 3, 4);
}

// Icona batteria 24x12 (+ polo) con riempimento proporzionale, percentuale e fulmine se in USB.
// Disegna verso sinistra a partire da rightX; restituisce la larghezza occupata.
int16_t drawPowerIndicator(int16_t rightX, int16_t baseY) {
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_helvB10_tf);
  const int16_t bodyW = 28, bodyH = 14;
  int16_t top = baseY - 13;

  if (!batteryPresent()) {
    // Solo USB: fulmine + scritta
    const char* t = "USB";
    int16_t tw = u8g2.getUTF8Width(t);
    u8g2.drawUTF8(rightX - tw, baseY, t);
    drawBolt(rightX - tw - 13, top - 1);
    return tw + 13;
  }

  int16_t bodyX = rightX - 2 - bodyW;
  u8g2.drawFrame(bodyX, top, bodyW, bodyH);
  u8g2.drawBox(bodyX + bodyW, top + 4, 2, bodyH - 8);
  uint8_t pct = power.pct > 100 ? 100 : power.pct;
  int16_t fillW = (int16_t)(((int32_t)(bodyW - 4) * pct + 50) / 100);
  if (pct > 0 && fillW < 1) fillW = 1;
  if (isCharging()) fillW = chargeAnimFill(fillW, bodyW - 4);   // Animazione di carica
  if (fillW > 0) u8g2.drawBox(bodyX + 2, top + 2, fillW, bodyH - 4);

  char pctBuf[8];
  snprintf(pctBuf, sizeof(pctBuf), "%u%%", (unsigned)pct);
  int16_t tw = u8g2.getUTF8Width(pctBuf);
  int16_t textX = bodyX - 4 - tw;
  u8g2.drawUTF8(textX, baseY, pctBuf);

  int16_t used = rightX - textX;
  if (onExternalPower()) {
    drawBolt(textX - 13, top - 1);
    used += 13;
  }
  return used;
}

// Barra del titolo invertita usata dalle schermate a pagina intera
void drawTitleBar(const char* title, const char* rightText) {
  u8g2.setDrawColor(1);
  u8g2.drawBox(0, 0, SCREEN_WIDTH, 40);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_helvB14_tf);
  u8g2.drawUTF8(12, 28, title);
  if (rightText != nullptr && rightText[0] != '\0') {
    u8g2.setFont(u8g2_font_helvB10_tf);
    u8g2.drawUTF8(SCREEN_WIDTH - 12 - u8g2.getUTF8Width(rightText), 26, rightText);
  }
  u8g2.setDrawColor(1);
}

// Finestra OTA aperta (tasto 5 s o comando MQTT): il display resta sveglio in attesa di Arduino IDE
void drawOtaWindowScreen() {
  u8g2.clearBuffer();
  char line[64];
  char batt[24];
  if (batteryPresent()) snprintf(batt, sizeof(batt), "BATT %u%%", (unsigned)power.pct);
  else                  snprintf(batt, sizeof(batt), "USB");
  drawTitleBar("PRONTO PER L'OTA", batt);

  u8g2.setFont(u8g2_font_helvB12_tf);
  drawCenteredUTF8(68, "In attesa del firmware da Arduino IDE");

  uint32_t now = millis();
  uint32_t remSec = ((int32_t)(g_otaWindowUntilMs - now) > 0) ? (g_otaWindowUntilMs - now + 999UL) / 1000UL : 0;
  char tBuf[16];
  formatMinSec(remSec, tBuf, sizeof(tBuf));
  u8g2.setFont(u8g2_font_helvB24_tf);
  drawCenteredUTF8(122, tBuf);
  u8g2.setFont(u8g2_font_helvR10_tf);
  drawCenteredUTF8(142, "tempo rimanente");

  u8g2.setFont(u8g2_font_helvB10_tf);
  snprintf(line, sizeof(line), "Strumenti > Porta > %s", OTA_HOSTNAME);
  drawCenteredUTF8(178, line);
  u8g2.setFont(u8g2_font_helvR10_tf);
  if (sysState.wifiConnected) {
    IPAddress ip = WiFi.localIP();
    snprintf(line, sizeof(line), "%s.local  (%u.%u.%u.%u)", OTA_HOSTNAME, ip[0], ip[1], ip[2], ip[3]);
  } else {
    snprintf(line, sizeof(line), "Connessione al Wi-Fi in corso...");
  }
  drawCenteredUTF8(200, line);

  if (power.source == PSRC_BATTERY && power.pct < BATT_LOW_PCT) {
    u8g2.setFont(u8g2_font_helvB10_tf);
    drawCenteredUTF8(228, "Batteria bassa: collega l'USB prima di aggiornare");
  } else if (power.source == PSRC_BATTERY) {
    u8g2.setFont(u8g2_font_helvR10_tf);
    snprintf(line, sizeof(line), "A batteria: %u%% (%.2f V)", (unsigned)power.pct, power.mv / 1000.0f);
    drawCenteredUTF8(228, line);
  }

  u8g2.drawHLine(0, 252, SCREEN_WIDTH);
  u8g2.drawHLine(0, 253, SCREEN_WIDTH);
  u8g2.setFont(u8g2_font_helvR08_tf);
  drawCenteredUTF8(272, "La finestra si allunga da sola durante un aggiornamento");
  drawCenteredUTF8(290, "Premi un tasto per chiuderla");
  u8g2.sendBuffer();
}

// Batteria esaurita: Wi-Fi spento, controllo periodico finche' non si collega l'USB
// Schermata "In carica" (qualche secondo all'aggancio dell'USB): batteria grande con
// segmenti che si accendono uno dopo l'altro dal livello attuale fino al pieno
void drawChargingScreen() {
  u8g2.clearBuffer();
  char line[64];
  bool full = !isCharging();
  drawTitleBar(full ? "BATTERIA CARICA" : "IN CARICA", "USB");

  const int16_t bx = 110, by = 66, bw = 170, bh = 84, seg = 5;
  u8g2.drawFrame(bx, by, bw, bh);
  u8g2.drawFrame(bx + 1, by + 1, bw - 2, bh - 2);
  u8g2.drawBox(bx + bw, by + 26, 10, bh - 52);

  const int16_t innerX = bx + 6, innerW = bw - 12, gap = 4;
  const int16_t segW = (innerW - gap * (seg - 1)) / seg;
  uint8_t lit = (uint8_t)((power.pct + 19) / 20);          // Segmenti pieni per il livello reale
  if (lit > seg) lit = seg;
  if (!full) {
    uint8_t extra = (uint8_t)(((seg - lit) * chargeAnimPhase() + 2) / 3);
    lit = (uint8_t)(lit + extra);
    if (lit > seg) lit = seg;
  }
  for (uint8_t i = 0; i < seg; i++) {
    int16_t sx = innerX + i * (segW + gap);
    if (i < lit) u8g2.drawBox(sx, by + 6, segW, bh - 12);
    else         u8g2.drawFrame(sx, by + 6, segW, bh - 12);
  }
  // Fulmine grande al centro: bianco pieno con bordo nero, leggibile sui segmenti pieni e vuoti
  const int16_t cx = bx + bw / 2, cy = by + bh / 2;
  static const int8_t bolt[4][6] = {          // Poligono A(8,-30) B(-16,4) C(-2,4) D(-8,30) E(16,-4) F(2,-4)
    {  8, -30, -16,  4, -2,  4 },             // A B C
    {  8, -30,  -2,  4,  2, -4 },             // A C F
    {  2,  -4,  -2,  4, -8, 30 },             // F C D
    {  2,  -4,  -8, 30, 16, -4 },             // F D E
  };
  for (uint8_t pass = 0; pass < 2; pass++) {
    u8g2.setDrawColor(pass == 0 ? 1 : 0);
    const int8_t r = (pass == 0) ? 2 : 0;
    for (int8_t dx = -r; dx <= r; dx++) {
      for (int8_t dy = -r; dy <= r; dy++) {
        for (uint8_t t = 0; t < 4; t++) {
          u8g2.drawTriangle(cx + bolt[t][0] + dx, cy + bolt[t][1] + dy,
                            cx + bolt[t][2] + dx, cy + bolt[t][3] + dy,
                            cx + bolt[t][4] + dx, cy + bolt[t][5] + dy);
        }
      }
    }
  }
  u8g2.setDrawColor(1);

  u8g2.setFont(u8g2_font_helvB18_tf);
  snprintf(line, sizeof(line), "%u%%", (unsigned)power.pct);
  drawCenteredUTF8(190, line);
  u8g2.setFont(u8g2_font_helvR10_tf);
  snprintf(line, sizeof(line), "Tensione batteria: %.2f V", power.mv / 1000.0f);
  drawCenteredUTF8(214, line);
  drawCenteredUTF8(234, full ? "Alimentazione USB collegata" : "Alimentazione USB collegata: batteria in carica");

  u8g2.drawHLine(0, 252, SCREEN_WIDTH);
  u8g2.drawHLine(0, 253, SCREEN_WIDTH);
  u8g2.setFont(u8g2_font_helvR08_tf);
  drawCenteredUTF8(272, "Display sempre acceso finche' resta collegato");
  drawCenteredUTF8(290, "Premi un tasto per tornare al meteo");
  u8g2.sendBuffer();
}

// Tasto tenuto premuto: conto alla rovescia verso la finestra OTA, cosi' si sa quando lasciarlo
void drawHoldHintScreen() {
  u8g2.clearBuffer();
  char line[64];
  drawTitleBar("TASTO PREMUTO", "");

  u8g2.setFont(u8g2_font_helvB14_tf);
  drawCenteredUTF8(80, "Continua a tenere premuto");
  u8g2.setFont(u8g2_font_helvR10_tf);
  drawCenteredUTF8(102, "per aprire la finestra di aggiornamento OTA");

  uint8_t left = (uint8_t)(OTA_HOLD_MS / 1000UL) - g_holdHintSec;
  snprintf(line, sizeof(line), "%u", (unsigned)left);
  u8g2.setFont(u8g2_font_helvB24_tf);
  drawCenteredUTF8(156, line);

  // Barra di avanzamento
  const int16_t px = 60, py = 176, pw = SCREEN_WIDTH - 120, ph = 18;
  u8g2.drawFrame(px, py, pw, ph);
  int16_t fill = (int16_t)((pw - 4) * (uint32_t)g_holdHintSec / (OTA_HOLD_MS / 1000UL));
  u8g2.drawBox(px + 2, py + 2, fill, ph - 4);

  u8g2.setFont(u8g2_font_helvR10_tf);
  drawCenteredUTF8(222, "Lascia il tasto per annullare");

  u8g2.drawHLine(0, 252, SCREEN_WIDTH);
  u8g2.drawHLine(0, 253, SCREEN_WIDTH);
  u8g2.setFont(u8g2_font_helvR08_tf);
  drawCenteredUTF8(272, "Usa KEY o BOOT, non PWR:");
  drawCenteredUTF8(290, "tenendo premuto PWR la scheda si spegne");
  u8g2.sendBuffer();
}

void drawCriticalBatteryScreen() {
  u8g2.clearBuffer();
  char line[64];
  drawTitleBar("BATTERIA ESAURITA", "");

  // Batteria vuota grande al centro
  const int16_t bx = 130, by = 62, bw = 130, bh = 60;
  u8g2.drawFrame(bx, by, bw, bh);
  u8g2.drawFrame(bx + 1, by + 1, bw - 2, bh - 2);
  u8g2.drawBox(bx + bw, by + 18, 8, bh - 36);
  u8g2.drawBox(bx + 6, by + 6, 6, bh - 12);

  u8g2.setFont(u8g2_font_helvB14_tf);
  drawCenteredUTF8(158, "Collega il cavo USB-C");
  u8g2.setFont(u8g2_font_helvR10_tf);
  snprintf(line, sizeof(line), "Tensione batteria: %.2f V", power.mv / 1000.0f);
  drawCenteredUTF8(184, line);
  drawCenteredUTF8(204, "Aggiornamenti sospesi per proteggere la batteria.");
  if (weather.hasEverReceived) {
    snprintf(line, sizeof(line), "Ultimi dati meteo: %s", weather.lastUpdateTimestamp);
    drawCenteredUTF8(224, line);
  }

  u8g2.drawHLine(0, 252, SCREEN_WIDTH);
  u8g2.drawHLine(0, 253, SCREEN_WIDTH);
  u8g2.setFont(u8g2_font_helvR08_tf);
  snprintf(line, sizeof(line), "Nuovo controllo tra %d min o alla pressione di un tasto", BATT_CRITICAL_CHECK_MIN);
  drawCenteredUTF8(272, line);
  drawCenteredUTF8(290, "Con l'USB collegata il display riparte da solo");
  u8g2.sendBuffer();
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

  // Indicatore di alimentazione all'estrema destra, stato a sinistra dell'indicatore
  int16_t powerW = drawPowerIndicator(SCREEN_WIDTH - 6, 20);
  int16_t rightEdge = SCREEN_WIDTH - 6 - powerW - 8;
  u8g2.setFont(u8g2_font_helvB10_tf);

  char statusMsg[32];
  bool isAlert = evaluateTopRightStatus(statusMsg, sizeof(statusMsg));

  int16_t statusW = u8g2.getUTF8Width(statusMsg);
  if (isAlert) {
    int16_t boxW = statusW + 14;
    int16_t boxX = rightEdge - boxW;
    u8g2.setDrawColor(1);
    u8g2.drawRBox(boxX, 4, boxW, 22, 3);
    u8g2.setDrawColor(0);
    u8g2.drawUTF8(boxX + 7, 20, statusMsg);
    u8g2.setDrawColor(1);
  } else {
    u8g2.setDrawColor(1);
    u8g2.drawUTF8(rightEdge - 2 - statusW, 20, statusMsg);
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

// ---------------------------------------------------------------------------
// Storico e frecce di tendenza
// ---------------------------------------------------------------------------
const int16_t TREND_INVALID = INT16_MIN;

TrendSample& trendAt(uint8_t i) {   // i = 0 piu' vecchio ... trendCount-1 piu' recente
  uint8_t idx = (uint8_t)((rtcState.trendHead + TREND_SAMPLES - rtcState.trendCount + i) % TREND_SAMPLES);
  return rtcState.trend[idx];
}

void recordTrendSample(uint32_t epoch) {
  TrendSample smp;
  smp.epoch   = epoch;
  smp.temp10  = weather.tempOk  ? (int16_t)lroundf(weather.temperature * 10.0f) : TREND_INVALID;
  smp.press10 = weather.pressOk ? (int16_t)lroundf(weather.pressure * 10.0f - 10000.0f) : TREND_INVALID;

  // Due messaggi a meno di 4 minuti: si aggiorna l'ultimo campione invece di aggiungerne uno
  if (rtcState.trendCount > 0) {
    TrendSample& last = trendAt(rtcState.trendCount - 1);
    if (epoch < last.epoch) {           // Orologio tornato indietro: storico non affidabile
      rtcState.trendCount = 0;
    } else if (epoch - last.epoch < 240UL) {
      last = smp;
      return;
    }
  }
  rtcState.trend[rtcState.trendHead] = smp;
  rtcState.trendHead = (uint8_t)((rtcState.trendHead + 1) % TREND_SAMPLES);
  if (rtcState.trendCount < TREND_SAMPLES) rtcState.trendCount++;
}

// Variazione normalizzata sul periodo di riferimento (es. per ora o per 3 ore).
// Serve almeno minSpanSec di storico; il campione recente deve essere ancora attuale.
bool computeTrend(bool pressure, uint32_t windowSec, uint32_t minSpanSec, uint32_t perSec, float& outDelta) {
  if (rtcState.trendCount < 2 || weather.isStale) return false;
  time_t nowEpoch = 0;
  if (!isSystemTimeValid(nullptr, &nowEpoch)) return false;

  int16_t newestVal = TREND_INVALID, oldestVal = TREND_INVALID;
  uint32_t newestEpoch = 0, oldestEpoch = 0;
  for (int16_t i = rtcState.trendCount - 1; i >= 0; i--) {
    TrendSample& smp = trendAt((uint8_t)i);
    int16_t v = pressure ? smp.press10 : smp.temp10;
    if (v == TREND_INVALID) continue;
    if (newestVal == TREND_INVALID) {
      if ((uint32_t)nowEpoch > smp.epoch + 2400UL) return false;   // Ultimo dato troppo vecchio
      newestVal = v; newestEpoch = smp.epoch;
      continue;
    }
    if (newestEpoch - smp.epoch > windowSec) break;
    oldestVal = v; oldestEpoch = smp.epoch;
  }
  if (oldestVal == TREND_INVALID) return false;
  uint32_t span = newestEpoch - oldestEpoch;
  if (span < minSpanSec) return false;
  outDelta = ((float)(newestVal - oldestVal) / 10.0f) * (float)perSec / (float)span;
  return true;
}

int8_t trendLevel(float delta, float steady, float fast) {
  float a = fabsf(delta);
  if (a < steady) return 0;
  int8_t lvl = (a >= fast) ? 2 : 1;
  return (delta > 0) ? lvl : (int8_t)-lvl;
}

// Freccia 11x13 px: su/giu' (doppia se rapida) o orizzontale se stabile
int16_t drawTrendArrow(int16_t x, int16_t y, int8_t level) {
  if (level == 0) {
    u8g2.drawBox(x, y + 5, 7, 3);
    u8g2.drawTriangle(x + 6, y + 1, x + 6, y + 11, x + 11, y + 6);
    return 12;
  }
  int16_t w = 0;
  uint8_t count = (level == 2 || level == -2) ? 2 : 1;
  for (uint8_t k = 0; k < count; k++) {
    int16_t ax = x + k * 8;            // Doppia freccia: le due punte si sovrappongono un po'
    if (level > 0) {
      u8g2.drawTriangle(ax + 5, y, ax, y + 6, ax + 11, y + 6);
      u8g2.drawBox(ax + 4, y + 6, 3, 7);
    } else {
      u8g2.drawBox(ax + 4, y, 3, 7);
      u8g2.drawTriangle(ax, y + 7, ax + 11, y + 7, ax + 5, y + 13);
    }
    w = (int16_t)(ax - x + 12);
  }
  return w;
}

// Tendenza nella barra del titolo di un riquadro (testo bianco su nero), allineata a destra
// minX = fine del titolo: se il valore non ci sta resta solo la freccia
void drawTrendInHeader(int16_t minX, int16_t rightX, int16_t baseY, int8_t level, const char* text) {
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_helvB10_tf);
  int16_t tw = u8g2.getUTF8Width(text);
  int16_t aw = (level == 2 || level == -2) ? 20 : 12;
  int16_t x  = rightX - tw;
  if (x - 4 - aw >= minX + 8) {
    u8g2.drawUTF8(x, baseY, text);
    drawTrendArrow(x - 4 - aw, baseY - 12, level);
  } else {
    drawTrendArrow(rightX - aw, baseY - 12, level);
  }
  u8g2.setDrawColor(1);
}

void drawWeatherTrends(int16_t tempTitleEnd, int16_t tempRightX, int16_t tempBaseY,
                       int16_t pressTitleEnd, int16_t pressRightX, int16_t pressBaseY) {
  char buf[16];
  float d = 0.0f;
  if (weather.tempOk && computeTrend(false, 3600UL + 300UL, 1800UL, 3600UL, d)) {
    if (fabsf(d) < 0.05f) d = 0.0f;
    snprintf(buf, sizeof(buf), "%+.1f°/h", d);
    drawTrendInHeader(tempTitleEnd, tempRightX, tempBaseY, trendLevel(d, TREND_TEMP_STEADY_C_H, TREND_TEMP_FAST_C_H), buf);
  }
  if (weather.pressOk && computeTrend(true, 3UL * 3600UL + 300UL, 3600UL, 3UL * 3600UL, d)) {
    if (fabsf(d) < 0.05f) d = 0.0f;
    snprintf(buf, sizeof(buf), "%+.1f/3h", d);
    drawTrendInHeader(pressTitleEnd, pressRightX, pressBaseY, trendLevel(d, TREND_PRESS_STEADY_HPA, TREND_PRESS_FAST_HPA), buf);
  }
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
  u8g2.setFont(u8g2_font_helvB10_tf);
  drawWeatherTrends(leftX + 8 + u8g2.getUTF8Width("TEMPERATURA"), leftX + leftW - 8, centerTopY + 18,
                    rightX + 7 + u8g2.getUTF8Width("PRESSIONE"), rightX + rightW - 8, centerTopY + boxH1 + gapY + 18);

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
  ty = dY + 34;
  const int16_t dLineH = 13;   // 5 righe nel pannello del display
  if (sysState.wifiConnected) {
    IPAddress ip = WiFi.localIP();
    snprintf(line, sizeof(line), "IP: %u.%u.%u.%u (%ld dBm) | MQTT: %s",
             ip[0], ip[1], ip[2], ip[3], (long)WiFi.RSSI(),
             sysState.mqttConnected ? "OK" : "OFFLINE");
  } else {
    snprintf(line, sizeof(line), "WiFi ESP: DISCONNESSO | MQTT: OFFLINE");
  }
  u8g2.drawUTF8(x + 8, ty, line); ty += dLineH;

  uint32_t remSec = 0;
  uint32_t elapsedP = (uint32_t)(millis() - sysState.page2EnteredMs);
  if (elapsedP < PAGE2_AUTO_RETURN_MS) {
    remSec = (PAGE2_AUTO_RETURN_MS - elapsedP + 999UL) / 1000UL;
  }
  char up[16];
  formatDuration(millis() / 1000UL, up, sizeof(up));
  snprintf(line, sizeof(line), "Uptime: %s | RAM: %luKB | Auto-esc: %lus",
           up, (unsigned long)(ESP.getFreeHeap() / 1024UL), (unsigned long)remSec);
  u8g2.drawUTF8(x + 8, ty, line); ty += dLineH;

  snprintf(line, sizeof(line), "Diag ricevuta: %s", stHealth.lastDiagTimestamp);
  u8g2.drawUTF8(x + 8, ty, line); ty += dLineH;

  snprintf(line, sizeof(line), "Risparmio: CPU %lu MHz | WiFi sleep: %s | LCD: %s",
           (unsigned long)getCpuFrequencyMhz(),
           (POWER_WIFI_MODEM_SLEEP != 0 && !sysState.otaInProgress && !g_otaWindowActive) ? "ON" : "OFF",
           g_lcdLowPower ? "Low Power 1Hz" : "High Power");
  u8g2.drawUTF8(x + 8, ty, line); ty += dLineH;

  char autoBuf[16];
  bool measured = false;
  formatAutonomy(estimateAutonomyHours(measured), autoBuf, sizeof(autoBuf));
  const char* modeTxt = (power.runMode == RUN_ECO) ? "Risparmio" : "Sempre acceso";
  if (!batteryPresent()) {
    snprintf(line, sizeof(line), "Batteria: non rilevata | Alim.: USB | %s", modeTxt);
  } else if (onExternalPower()) {
    snprintf(line, sizeof(line), "Batteria: %.2f V %u%% | Alim.: %s | %s",
             power.mv / 1000.0f, (unsigned)power.pct, powerSourceText(), modeTxt);
  } else {
    snprintf(line, sizeof(line), "Batteria: %.2f V %u%% | %s | Autonomia: %s (%s)",
             power.mv / 1000.0f, (unsigned)power.pct, modeTxt, autoBuf, measured ? "misurata" : "stima");
  }
  u8g2.drawUTF8(x + 8, ty, line);
}

void renderScreen() {
  if (otaUi.phase != OTA_PHASE_IDLE) {
    drawOtaScreen();   // La pagina OTA ha la precedenza su tutte le altre
    return;
  }
  if (power.critical) {
    drawCriticalBatteryScreen();
    return;
  }
  if (g_otaWindowActive) {
    drawOtaWindowScreen();
    return;
  }
  if (g_holdHintSec > 0) {
    drawHoldHintScreen();
    return;
  }
  if (chargeSplashActive()) {
    drawChargingScreen();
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
// Stato temporale del dato meteo ripreso dalla RTC memory (messaggio gia' visto prima del sonno):
// orario dell'ultimo cambiamento, eta' per il controllo "non aggiornato" e titolo della pioggia.
void applyStoredWeatherTiming() {
  time_t nowEpoch = 0;
  bool timeOk = isSystemTimeValid(nullptr, &nowEpoch);

  weather.hasPrevRainRx    = (rtcState.hasPrevRain != 0);
  weather.prevRainEpoch    = (time_t)rtcState.prevRainEpoch;
  weather.prevRainRxMillis = millis();
  snprintf(weather.rainCardTitle, sizeof(weather.rainCardTitle), "%s",
           rtcState.rainTitle[0] ? rtcState.rainTitle : "PIOGGIA");

  uint32_t changed = rtcState.weatherChangeEpoch;
  if (changed > 0 && timeOk && (uint32_t)nowEpoch >= changed) {
    uint32_t ageSec = (uint32_t)nowEpoch - changed;
    if (ageSec > 30UL * 86400UL) ageSec = 30UL * 86400UL;
    weather.lastRxMillis = millis() - ageSec * 1000UL;   // Aritmetica unsigned: l'eta' resta corretta
    weather.isStale      = ((uint64_t)ageSec * 1000ULL >= STALE_DATA_TIMEOUT_MS);
    formatEpochShort(changed, weather.lastUpdateTimestamp, sizeof(weather.lastUpdateTimestamp));
  } else {
    weather.lastRxMillis = millis();
    weather.isStale      = false;
    snprintf(weather.lastUpdateTimestamp, sizeof(weather.lastUpdateTimestamp), "Agg. ricevuto");
  }
  sysState.waitingNtpSync = false;   // L'orario del dato non va sostituito con quello attuale
}

// Salva nella RTC memory l'ultimo messaggio meteo nuovo (per il ridisegno al risveglio)
void storeWeatherInRtc(const byte* payload, unsigned int length, uint32_t hash) {
  time_t nowEpoch = 0;
  bool timeOk = isSystemTimeValid(nullptr, &nowEpoch);
  if (length <= RTC_WEATHER_MAX) {
    memcpy(rtcState.weatherPayload, payload, length);
    rtcState.weatherLen = (uint16_t)length;
  } else {
    rtcState.weatherLen = 0;
  }
  rtcState.weatherHash        = hash;
  rtcState.weatherChangeEpoch = timeOk ? (uint32_t)nowEpoch : 0;
  if (timeOk) recordTrendSample((uint32_t)nowEpoch);
  rtcState.hasPrevRain        = weather.hasPrevRainRx ? 1 : 0;
  rtcState.prevRainEpoch      = (uint32_t)weather.prevRainEpoch;
  snprintf(rtcState.rainTitle, sizeof(rtcState.rainTitle), "%s", weather.rainCardTitle);
}

// restored = true: messaggio ripreso dalla RTC memory all'avvio
void processWeatherPayload(const byte* payload, unsigned int length, bool restored) {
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

  // Il primo messaggio dopo ogni connessione MQTT e' quello "retained": se coincide con quello
  // gia' visto prima del sonno non e' un dato nuovo e mantiene l'orario originale.
  uint32_t hash = fnv1aHash(payload, length);
  bool sameAsStored = (rtcState.weatherLen > 0 && rtcState.weatherHash == hash);
  bool oldCopy = restored || (g_firstWeatherSinceConn && sameAsStored);
  if (!restored) g_firstWeatherSinceConn = false;

  uint32_t nowMs = millis();
  if (anyValid) {
    weather.hasEverReceived = true;
    if (oldCopy) {
      applyStoredWeatherTiming();
    } else {
      if (currentRainValid) {
        updateRainIntervalTitle(nowMs);
      }
      weather.isStale      = false;
      weather.lastRxMillis = nowMs;
      captureWeatherTimestamp();
      storeWeatherInRtc(payload, length, hash);
    }
  }

  weather.lastPacketHadAnomaly = anyInvalid;
  sysState.needsRedraw         = true;
}

// restored = true: report ripreso dalla RTC memory all'avvio
void processStationErrorPayload(const byte* payload, unsigned int length, bool restored) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload, length);

  ModStatus prevMods[MOD_COUNT];
  for (uint8_t m = 0; m < MOD_COUNT; m++) prevMods[m] = getModuleStatus(m);
  bool prevParseError = stHealth.parseError;
  bool prevReceived   = stHealth.received;

  // Report gia' visto prima del sonno (ripreso dalla RTC o di nuovo "retained"): conta l'ora
  // di ricezione originale, non quella attuale
  uint32_t hash = fnv1aHash(payload, length);
  bool sameAsStored = (rtcState.diagLen > 0 && rtcState.diagHash == hash);
  bool oldCopy = restored || (g_firstDiagSinceConn && sameAsStored);
  if (!restored) g_firstDiagSinceConn = false;

  time_t nowEpoch = 0;
  bool timeOk = isSystemTimeValid(nullptr, &nowEpoch);
  uint32_t rxAgeSec = 0;
  bool haveRxEpoch = oldCopy && rtcState.diagRxEpoch > 0 && timeOk && (uint32_t)nowEpoch >= rtcState.diagRxEpoch;
  if (haveRxEpoch) {
    rxAgeSec = (uint32_t)nowEpoch - rtcState.diagRxEpoch;
    if (rxAgeSec > 30UL * 86400UL) rxAgeSec = 30UL * 86400UL;
  }
  if (!oldCopy) {
    if (length <= RTC_DIAG_MAX) {
      memcpy(rtcState.diagPayload, payload, length);
      rtcState.diagLen = (uint16_t)length;
    } else {
      rtcState.diagLen = 0;
    }
    rtcState.diagHash    = hash;
    rtcState.diagRxEpoch = timeOk ? (uint32_t)nowEpoch : 0;
  }

  stHealth.received     = true;
  stHealth.lastRxMillis = millis() - rxAgeSec * 1000UL;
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

    if (haveRxEpoch) {
      formatEpochShort(rtcState.diagRxEpoch, stHealth.lastDiagTimestamp, sizeof(stHealth.lastDiagTimestamp));
    } else if (!formatCurrentTimeStr(stHealth.lastDiagTimestamp, sizeof(stHealth.lastDiagTimestamp))) {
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

// Comandi per il display (topic MQTT_CMD_TOPIC). Pubblicati "retained" arrivano anche quando
// il display dorme: vengono eseguiti al risveglio successivo e poi cancellati.
void processCommandPayload(const byte* payload, unsigned int length) {
  char cmd[16];
  unsigned int n = 0;
  for (unsigned int i = 0; i < length && n < sizeof(cmd) - 1; i++) {
    char c = (char)payload[i];
    if (c == ' ' || c == '\r' || c == '\n' || c == '"') continue;
    cmd[n++] = (char)tolower((unsigned char)c);
  }
  cmd[n] = '\0';
  if (n == 0) return;

  Serial.printf("[MQTT] Comando ricevuto: %s\n", cmd);
  if (strcmp(cmd, "ota") == 0) {
    openOtaWindow();
  } else {
    Serial.println("[MQTT] Comando sconosciuto (validi: ota)");
  }
  g_cmdClearPending = true;
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  if (topic == nullptr || payload == nullptr || length == 0 || length > MQTT_MAX_PAYLOAD) return;
  if (strcmp(topic, MQTT_WEATHER_TOPIC) == 0) {
    processWeatherPayload(payload, length, false);
    g_rxWeatherThisWake = true;
  } else if (strcmp(topic, MQTT_ERROR_TOPIC) == 0) {
    processStationErrorPayload(payload, length, false);
    g_rxDiagThisWake = true;
  } else if (strcmp(topic, MQTT_CMD_TOPIC) == 0) {
    processCommandPayload(payload, length);
  }
}

// All'avvio ridisegna subito l'ultimo stato noto, senza aspettare Wi-Fi e MQTT
void restoreFromRtc() {
  if (rtcState.weatherLen > 0) {
    processWeatherPayload(rtcState.weatherPayload, rtcState.weatherLen, true);
  }
  if (rtcState.diagLen > 0) {
    processStationErrorPayload(rtcState.diagPayload, rtcState.diagLen, true);
  }
  if (rtcState.weatherLen > 0 || rtcState.diagLen > 0) {
    Serial.printf("[RTC] Ripristinati dati meteo (%u B) e diagnostica (%u B)\n",
                  rtcState.weatherLen, rtcState.diagLen);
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
      noteUserActivity();
      if (btn.stableState == LOW) {
        btn.pressStartMs   = now;
        btn.longPressFired = false;
        btn.veryLongFired  = false;
        btn.ignoreRelease  = false;
      } else if (btn.veryLongFired) {
        btn.ignoreRelease = false;              // Rilascio dopo l'apertura della finestra OTA
      } else if (btn.longPressFired) {
        // Rilasciato tra 2 e 5 s: rinfresco dei registri del pannello (prima avveniva a 2 s,
        // a tasto ancora premuto, e lo schermo lampeggiava a meta' della pressione per l'OTA)
        btn.ignoreRelease = false;
        g_holdHintSec = 0;
        refreshDisplayRegisters();
      } else if (btn.ignoreRelease) {
        btn.ignoreRelease = false;              // Rilascio del tasto che ha risvegliato il display
        if (g_holdHintSec) { g_holdHintSec = 0; sysState.needsRedraw = true; }
      } else {
        if (g_holdHintSec) { g_holdHintSec = 0; sysState.needsRedraw = true; }
        if (otaUi.phase == OTA_PHASE_ERROR) {   // Un tasto chiude subito la schermata di errore OTA
          closeOtaScreen();
          return;
        }
        if (chargeSplashActive()) {             // Un tasto chiude subito la schermata "In carica"
          g_chargeSplashUntilMs = 0;
          sysState.needsRedraw  = true;
          return;
        }
        if (g_otaWindowActive && otaUi.phase == OTA_PHASE_IDLE) {
          closeOtaWindow("chiusa con un tasto");
          return;
        }
        uint8_t nextP = (sysState.currentPage + 1) % PAGE_COUNT;
        switchToPage(nextP);
      }
    } else if (btn.stableState == LOW) {
      uint32_t held = (uint32_t)(now - btn.pressStartMs);
      if (!btn.veryLongFired) {
        g_lastUserActivityMs = now;             // A batteria resta sveglio finche' il tasto e' premuto
        if (!btn.longPressFired && held >= 2000UL) btn.longPressFired = true;
        if (held >= OTA_HOLD_MS) {
          btn.veryLongFired  = true;
          btn.longPressFired = true;
          g_holdHintSec      = 0;
          if (g_otaWindowActive) sysState.needsRedraw = true;
          else                   openOtaWindow();   // 5 s: finestra per l'aggiornamento OTA
        } else if (held >= 1000UL && otaUi.phase == OTA_PHASE_IDLE && !g_otaWindowActive) {
          uint8_t sec = (uint8_t)(held / 1000UL);   // Conto alla rovescia a schermo
          if (sec != g_holdHintSec) {
            g_holdHintSec        = sec;
            sysState.needsRedraw = true;
          }
        }
      }
    }
  }
}

void noteUserActivity() {
  g_lastUserActivityMs = millis();
  g_interactive = true;
}

// Tasto premuto durante il risveglio (deep sleep -> EXT1): il rilascio non deve contare come
// un secondo cambio pagina, ma la pressione lunga (2 s / 5 s) resta disponibile.
void markWakeButton(ButtonTracker& btn) {
  if (digitalRead(btn.pin) == LOW) {
    btn.stableState    = LOW;
    btn.lastRawState   = LOW;
    btn.pressStartMs   = 0;       // Premuto dall'avvio
    btn.ignoreRelease  = true;
  }
}

void handlePage2AutoReturn() {
  if (sysState.currentPage == PAGE_WEATHER) return;
  if (g_otaWindowActive) {               // Durante la finestra OTA il timer riparte alla chiusura
    sysState.page2EnteredMs = millis();
    return;
  }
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
    noteUserActivity();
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

// L'OTA (e il suo annuncio mDNS) resta attivo sempre in modalita' continua; in risparmio
// energetico solo quando la finestra OTA e' aperta, per non allungare ogni risveglio.
bool otaAllowedNow() {
  return power.runMode == RUN_CONTINUOUS || g_otaWindowActive;
}

void openOtaWindow() {
  g_otaWindowActive   = true;
  g_otaWindowUntilMs  = millis() + (uint32_t)OTA_WINDOW_MIN * 60UL * 1000UL;
  noteUserActivity();
  applyWifiSleepMode();
  if (g_lowTxPower) {                    // Trasferimento OTA a potenza piena
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    g_lowTxPower = false;
  }
  if (sysState.wifiConnected) initArduinoOTA();
  power.statusDirty    = true;
  sysState.needsRedraw = true;
  Serial.printf("[OTA] Finestra di aggiornamento aperta per %d min\n", OTA_WINDOW_MIN);
}

void closeOtaWindow(const char* why) {
  if (!g_otaWindowActive) return;
  g_otaWindowActive = false;
  applyWifiSleepMode();
  power.statusDirty       = true;
  sysState.currentPage    = PAGE_WEATHER;
  sysState.needsRedraw    = true;
  Serial.printf("[OTA] Finestra di aggiornamento %s\n", why);
}

void handleOtaWindow() {
  if (!g_otaWindowActive) return;
  uint32_t now = millis();
  if (sysState.otaInProgress || otaUi.phase != OTA_PHASE_IDLE) {
    // Durante un trasferimento (o la schermata di esito) la finestra non scade
    if ((int32_t)(g_otaWindowUntilMs - now) < 60000L) g_otaWindowUntilMs = now + 60000UL;
    return;
  }
  if ((int32_t)(g_otaWindowUntilMs - now) <= 0) {
    closeOtaWindow("scaduta");
    g_interactive = false;              // A batteria si torna a dormire subito
    return;
  }
  static uint32_t lastTick = 0;
  if ((uint32_t)(now - lastTick) >= 1000UL) {   // Conto alla rovescia
    lastTick = now;
    sysState.needsRedraw = true;
  }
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

      // Canale e BSSID per la connessione rapida al prossimo risveglio
      rtcState.wifiValid      = 1;
      rtcState.wifiChannel    = (uint8_t)WiFi.channel();
      memcpy(rtcState.wifiBssid, WiFi.BSSID(), 6);
      rtcState.wifiFailStreak = 0;
      rtcState.lastRssi       = (int8_t)WiFi.RSSI();
      if (!g_usingCachedIp && STATIC_IP[0] == '\0') {
        // Indirizzo appena ottenuto dal DHCP: memorizzato per i prossimi risvegli
        time_t nowEpoch = 0;
        IPAddress gw = WiFi.gatewayIP(), mask = WiFi.subnetMask(), dns = WiFi.dnsIP();
        for (uint8_t i = 0; i < 4; i++) {
          rtcState.ipAddr[i] = ip[i]; rtcState.ipGw[i] = gw[i];
          rtcState.ipMask[i] = mask[i]; rtcState.ipDns[i] = dns[i];
        }
        rtcState.ipCacheValid = (ip[0] != 0 && gw[0] != 0) ? 1 : 0;
        rtcState.ipCacheEpoch = isSystemTimeValid(nullptr, &nowEpoch) ? (uint32_t)nowEpoch : 0;
      }
      lastMqttAttemptMs = millis() - MQTT_RETRY_INTERVAL_MS;   // Connessione MQTT subito

      if (!sysState.ntpConfigured && ntpSyncNeeded()) {
        configTzTime(NTP_TIMEZONE, NTP_SERVER_1, NTP_SERVER_2);
        g_ntpStartedThisBoot = true;
      }
      sysState.ntpConfigured = true;
      if (otaAllowedNow()) initArduinoOTA();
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
    uint32_t retryMs = (power.runMode == RUN_ECO) ? ECO_WIFI_RETRY_MS : WIFI_RETRY_INTERVAL_MS;
    if ((uint32_t)(now - lastWifiAttemptMs) >= retryMs) {
      lastWifiAttemptMs = now;
      sysState.wifiFailCount++;
      if (g_wifiFastAttempt) {
        // Canale/BSSID memorizzati non piu' validi (AP cambiato): si torna alla scansione completa
        g_wifiFastAttempt   = false;
        rtcState.wifiValid  = 0;
        Serial.println("[WIFI] Connessione rapida fallita, scansione completa...");
      }
      dropCachedIp("Wi-Fi non collegato");
      if (g_lowTxPower) {                 // Al nuovo tentativo potenza piena
        rtcState.lastRssi = 0;
        g_lowTxPower = false;
        WiFi.setTxPower(WIFI_POWER_19_5dBm);
      }

      if (sysState.wifiFailCount >= WIFI_MAX_FAILS_BEFORE_RESET) {
        Serial.println("[WIFI] Hard-reset radio Wi-Fi...");
        sysState.wifiFailCount = 0;
        WiFi.disconnect(true, true);
        WiFi.mode(WIFI_OFF);
        delay(50);
        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(false);
        applyWifiSleepMode();
        applyStaticIp();
      } else {
        WiFi.disconnect();
      }

      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }
}

// In modalita' continua l'NTP parte a ogni connessione; a batteria l'orologio interno prosegue
// durante il deep sleep e basta riallinearlo una volta all'ora.
bool ntpSyncNeeded() {
  if (power.runMode == RUN_CONTINUOUS) return true;
  time_t nowEpoch = 0;
  if (!isSystemTimeValid(nullptr, &nowEpoch)) return true;
  return rtcState.lastNtpEpoch == 0 || (uint32_t)nowEpoch < rtcState.lastNtpEpoch ||
         ((uint32_t)nowEpoch - rtcState.lastNtpEpoch) >= ECO_NTP_RESYNC_SEC;
}

void applyStaticIp() {
  if (STATIC_IP[0] == '\0') return;
  IPAddress ip, gw, mask, dns;
  if (!ip.fromString(STATIC_IP) || !gw.fromString(STATIC_GATEWAY) || !mask.fromString(STATIC_SUBNET)) {
    Serial.println("[WIFI] IP statico non valido: uso il DHCP");
    return;
  }
  if (STATIC_DNS[0] == '\0' || !dns.fromString(STATIC_DNS)) dns = gw;
  WiFi.config(ip, gw, mask, dns);
}

// Indirizzo del DHCP memorizzato: valido se recente e con l'orologio affidabile
void applyCachedIp() {
  g_usingCachedIp = false;
#if BATTERY_IP_CACHE
  if (power.runMode != RUN_ECO || STATIC_IP[0] != '\0' || !rtcState.ipCacheValid) return;
  time_t nowEpoch = 0;
  if (!isSystemTimeValid(nullptr, &nowEpoch)) return;
  if ((uint32_t)nowEpoch < rtcState.ipCacheEpoch ||
      (uint32_t)nowEpoch - rtcState.ipCacheEpoch >= (uint32_t)BATTERY_IP_CACHE_HOURS * 3600UL) {
    Serial.println("[WIFI] Rinnovo dell'indirizzo con il DHCP");
    return;
  }
  IPAddress ip(rtcState.ipAddr[0], rtcState.ipAddr[1], rtcState.ipAddr[2], rtcState.ipAddr[3]);
  IPAddress gw(rtcState.ipGw[0], rtcState.ipGw[1], rtcState.ipGw[2], rtcState.ipGw[3]);
  IPAddress mask(rtcState.ipMask[0], rtcState.ipMask[1], rtcState.ipMask[2], rtcState.ipMask[3]);
  IPAddress dns(rtcState.ipDns[0], rtcState.ipDns[1], rtcState.ipDns[2], rtcState.ipDns[3]);
  if (WiFi.config(ip, gw, mask, dns)) g_usingCachedIp = true;
#endif
}

// Torna al DHCP (indirizzo memorizzato non piu' valido)
void dropCachedIp(const char* why) {
  rtcState.ipCacheValid = 0;
  if (!g_usingCachedIp) return;
  g_usingCachedIp = false;
  Serial.printf("[WIFI] Indirizzo memorizzato scartato (%s): uso il DHCP\n", why);
  WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
}

// Potenza TX ridotta solo a batteria e con un segnale forte all'ultima connessione
void applyTxPower() {
  g_lowTxPower = false;
#if BATTERY_LOW_TX_POWER
  if (power.runMode == RUN_ECO && !g_otaWindowActive && rtcState.lastRssi != 0 &&
      rtcState.lastRssi >= BATTERY_LOW_TX_RSSI_DBM) {
    WiFi.setTxPower(WIFI_POWER_11dBm);
    g_lowTxPower = true;
    return;
  }
#endif
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
}

// Primo tentativo: a batteria con canale e BSSID memorizzati salta la scansione (~1-2 s in meno)
void startWifi() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  applyWifiSleepMode();
  applyStaticIp();
  applyCachedIp();
  applyTxPower();
  if (power.runMode == RUN_ECO && rtcState.wifiValid && rtcState.wifiChannel > 0) {
    g_wifiFastAttempt = true;
    WiFi.begin(WIFI_SSID, WIFI_PASS, rtcState.wifiChannel, rtcState.wifiBssid, true);
  } else {
    g_wifiFastAttempt = false;
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
  lastWifiAttemptMs = millis();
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
    if (g_cmdClearPending) {
      // Cancella il comando "retained" gia' eseguito (messaggio vuoto)
      if (mqttClient.publish(MQTT_CMD_TOPIC, (const uint8_t*)"", 0, true)) g_cmdClearPending = false;
    }
    // In risparmio energetico lo stato si pubblica una volta sola, prima del sonno (enterDeepSleep)
    bool awakeForUser = (power.runMode == RUN_CONTINUOUS) || g_interactive || g_otaWindowActive;
    if (awakeForUser &&
        (power.statusDirty || (uint32_t)(millis() - g_lastStatusPublishMs) >= STATUS_PUBLISH_INTERVAL_MS)) {
      publishDisplayStatus(0);
    }
    return;
  }

  uint32_t now = millis();
  if ((uint32_t)(now - lastMqttAttemptMs) >= MQTT_RETRY_INTERVAL_MS) {
    lastMqttAttemptMs = now;
    bool ok = (MQTT_USER[0] != '\0')
              ? mqttClient.connect(g_mqttClientId, MQTT_USER, MQTT_PASS)
              : mqttClient.connect(g_mqttClientId);

    if (!ok && g_usingCachedIp) {
      // Broker irraggiungibile con l'indirizzo memorizzato: al prossimo risveglio di nuovo DHCP
      rtcState.ipCacheValid = 0;
    }
    if (ok) {
      g_firstWeatherSinceConn = true;
      g_firstDiagSinceConn    = true;
      mqttClient.subscribe(MQTT_CMD_TOPIC);      // Per primo: il comando arriva prima dei dati
      mqttClient.subscribe(MQTT_WEATHER_TOPIC);
      mqttClient.subscribe(MQTT_ERROR_TOPIC);
      g_mqttSubscribedMs     = millis();
      sysState.mqttConnected = true;
      sysState.needsRedraw   = true;
      power.statusDirty      = true;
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
// 10b. GESTIONE ALIMENTAZIONE: RILEVAMENTO USB, STATO MQTT, DEEP SLEEP
// ============================================================================

// Stato del display su MQTT (retained): utile in Home Assistant per batteria e avvisi
void publishDisplayStatus(uint32_t nextWakeSec) {
  if (!mqttClient.connected()) return;
  char buf[512];
  long rssi = sysState.wifiConnected ? (long)WiFi.RSSI() : 0L;
  bool measured = false;
  int32_t autoH = estimateAutonomyHours(measured);
  char autoJson[48];
  if (autoH >= 0) snprintf(autoJson, sizeof(autoJson), "%ld,\"autonomy_src\":\"%s\"", (long)autoH, measured ? "measured" : "estimated");
  else            snprintf(autoJson, sizeof(autoJson), "null");
  snprintf(buf, sizeof(buf),
           "{\"fw\":\"%s\",\"batt_v\":%.2f,\"batt_pct\":%u,\"batt_present\":%s,\"charging\":%s,"
           "\"power\":\"%s\",\"mode\":\"%s\",\"low_battery\":%s,\"ota_window\":%s,"
           "\"autonomy_h\":%s,\"batt_ripple_mv\":%u,\"charge_step_mv\":%u,\"rssi\":%ld,\"wakes\":%lu,\"next_wake_s\":%lu,\"uptime_s\":%lu}",
           FW_VERSION, power.mv / 1000.0f, (unsigned)power.pct, batteryPresent() ? "true" : "false",
           isCharging() ? "true" : "false", powerSourceKey(), power.runMode == RUN_ECO ? "eco" : "continuous",
           (power.source == PSRC_BATTERY && power.pct <= BATT_LOW_PCT) ? "true" : "false",
           g_otaWindowActive ? "true" : "false", autoJson, (unsigned)power.rippleMv,
           (unsigned)rtcState.soc.learnedMv, rssi, (unsigned long)rtcState.wakeCount, (unsigned long)nextWakeSec,
           (unsigned long)(millis() / 1000UL));
  if (mqttClient.publish(MQTT_STATUS_TOPIC, buf, true)) {
    power.statusDirty     = false;
    g_lastStatusPublishMs = millis();
  }
}

void resetPowerHistory() {
  power.shortCount = 0;
  power.shortIdx   = 0;
  power.riseStreak = 0;
  power.dropStreak = 0;
  power.longCount  = 0;
  power.lastLongMs = millis();
  power.fastCount  = 0;
}

void onPowerSourceChanged(uint8_t oldSrc, uint8_t newSrc) {
  power.source = newSrc;
  uint8_t oldMode = power.runMode;
  power.runMode = decideRunMode(newSrc);
  power.critical = false;
  resetPowerHistory();
  if (newSrc == PSRC_USB) {
    socOnPlug(rtcState.soc, power.plugBaseMv, power.mv);
  } else if (newSrc == PSRC_BATTERY) {
    power.plugBaseMv = 0;
    rtcState.soc.restSec = 0.0f;
    g_chargeSplashUntilMs = 0;                    // Cavo tolto con la schermata "In carica" ancora aperta
    rtcState.ulpFalseWakes = 0;
  }
  updateSoc(power.mv, 0.0f);
  g_learnUntilMs = 0;
  updateBatterySession();
  power.statusDirty    = true;
  sysState.needsRedraw = true;
  if (newSrc == PSRC_USB && oldSrc != PSRC_USB) startChargeSplash();
  Serial.printf("[PWR] Alimentazione: %u -> %s | Modalita': %s\n", oldSrc, powerSourceText(),
                power.runMode == RUN_ECO ? "risparmio" : "continua");

  if (oldMode != power.runMode) {
    if (power.runMode == RUN_ECO) {
      // USB appena scollegata: si resta svegli per il tempo interattivo, poi si dorme
      noteUserActivity();
    } else {
      applyWifiSleepMode();
      if (sysState.wifiConnected) initArduinoOTA();
    }
  }
}

// Ogni 0,5 s: segue la tensione e cerca il gradino che fa il cavo quando si collega o si toglie
// (3 campioni concordi = ~1,5 s). A cella carica il gradino e' minimo: decidono le linee dati USB.
void handlePlugDetection() {
  uint32_t now = millis();
  if ((uint32_t)(now - power.lastFastMs) < BATT_FAST_SAMPLE_MS) return;
  power.lastFastMs = now;

  uint16_t s = readBatteryMv();
  power.mv = (power.mv == 0 || abs((int)s - (int)power.mv) > 300) ? s : (uint16_t)((power.mv * 7UL + s + 4UL) / 8UL);
  if (power.source == PSRC_USB_NO_BATT) return;   // Senza cella la tensione non dice nulla

  const uint8_t N = sizeof(power.fastRing) / sizeof(power.fastRing[0]);
  if (power.fastCount == N) {
    memmove(power.fastRing, power.fastRing + 1, sizeof(power.fastRing) - sizeof(power.fastRing[0]));
    power.fastCount = N - 1;
  }
  power.fastRing[power.fastCount++] = s;

  uint8_t src = power.source;
  uint16_t baseMv = 0;
  int8_t step = detectVoltageStep(power.fastRing, power.fastCount, &baseMv);
#if POWER_USB_SENSE_PIN >= 0
  if (usbSensePresent() != (src == PSRC_USB)) {
    delay(20);                                    // Antirimbalzo
    if (usbSensePresent() != (src == PSRC_USB)) src = usbSensePresent() ? PSRC_USB : PSRC_BATTERY;
  }
#else
  int8_t data = pollUsbDataLines();
  if (step != 0 && measureBatteryRipple() >= BATT_ABSENT_RIPPLE_MV) step = 0;   // Cella tolta, non cavo
  if (data == 1) {
    src = PSRC_USB;
  } else if (src != PSRC_USB && step > 0) {
    src = PSRC_USB;
  } else if (src != PSRC_BATTERY && (step < 0 || data == 0)) {
    src = PSRC_BATTERY;
  } else if (src == PSRC_USB && power.plugBaseMv > 0 && power.fastCount == N &&
             power.mv <= power.plugBaseMv + 5) {
    src = PSRC_BATTERY;                           // Tornata al livello di prima: falso allarme o cavo tolto
  }
  if (data == 0) power.dataLines = -1;            // Transizione gia' considerata
#endif

  if (src != power.source) {
    // La media lenta e' in ritardo sul gradino: si riparte dalla tensione attuale
    power.mv = s;
    if (src == PSRC_USB) power.plugBaseMv = (step > 0) ? baseMv : 0;
    onPowerSourceChanged(power.source, src);
  }
}

// Ogni 10 s: percentuale, cella presente o no e, senza pin dedicato, i segni lenti che il gradino
// non ha mostrato (tensione in salita o tenuta a 4,2 V = USB; calo costante in 1-3 ore = batteria)
void handleBatterySampling() {
  uint32_t now = millis();
  if ((uint32_t)(now - power.lastSampleMs) < BATT_SAMPLE_INTERVAL_MS) return;
  power.lastSampleMs = now;

  uint16_t s = readBatteryMv();
  float dt = (uint32_t)(now - g_lastSocMs) / 1000.0f;
  g_lastSocMs = now;
  if (updateSoc(power.mv + (onExternalPower() ? 0 : BATT_LOAD_COMP_MV), dt)) {
    sysState.needsRedraw = true;          // Aggiorna l'icona
  }

  // Cella presente o no: oscillazione rapida o salti tra letture successive
  power.rippleMv = measureBatteryRipple();
  uint16_t jump  = (power.lastRawMv > 0) ? (uint16_t)abs((int)s - (int)power.lastRawMv) : 0;
  power.lastRawMv = s;
  bool looksAbsent = batteryLooksAbsent(s, power.rippleMv) || jump >= BATT_ABSENT_JUMP_MV;
  if (looksAbsent) {
    if (power.absentStreak < 255) power.absentStreak++;
    power.presentStreak = 0;
  } else {
    if (power.presentStreak < 255) power.presentStreak++;
    power.absentStreak = 0;
  }
  bool noCell;
  if (power.source == PSRC_USB_NO_BATT) noCell = (power.presentStreak < 6);   // 1 minuto stabile per riconoscerla
  else                                  noCell = (power.absentStreak >= 2);

  uint8_t src = power.source;
#if POWER_USB_SENSE_PIN >= 0
  bool usb = usbSensePresent();
  if (usb) src = noCell ? PSRC_USB_NO_BATT : PSRC_USB;
  else     src = PSRC_BATTERY;
#else
  // Media dei campioni piu' vecchi dell'anello (2 minuti) come riferimento
  uint16_t ref = 0;
  if (power.shortCount >= 6) {
    uint32_t acc = 0;
    uint8_t  n   = power.shortCount / 2;
    for (uint8_t i = 0; i < n; i++) {
      uint8_t idx = (uint8_t)((power.shortIdx + 12 - power.shortCount + i) % 12);
      acc += power.shortRing[idx];
    }
    ref = (uint16_t)(acc / n);
  }
  power.shortRing[power.shortIdx] = power.mv;
  power.shortIdx = (power.shortIdx + 1) % 12;
  if (power.shortCount < 12) power.shortCount++;

  if (noCell) {
    src = PSRC_USB_NO_BATT;
  } else if (src == PSRC_USB_NO_BATT) {
    src = PSRC_USB;                          // Batteria inserita con l'USB collegata
  } else {
    bool rising  = (ref > 0 && power.mv >= ref + BATT_CHARGE_RISE_MV + 5);
    bool falling = (ref > 0 && power.mv + BATT_UNPLUG_DROP_MV <= ref);
    power.riseStreak = rising  ? power.riseStreak + 1 : 0;
    power.dropStreak = falling ? power.dropStreak + 1 : 0;

    bool holding = (src == PSRC_UNKNOWN) && power.mv >= BATT_USB_HOLD_MV;
    if (src != PSRC_USB && (holding || power.riseStreak >= 3)) {
      src = PSRC_USB;
    } else if (src != PSRC_BATTERY && power.dropStreak >= 3) {
      src = PSRC_BATTERY;
    } else if (src == PSRC_UNKNOWN && g_learnUntilMs != 0 && (int32_t)(now - g_learnUntilMs) >= 0) {
      // Accensione da spento senza segni di carica: si considera batteria (al primo risveglio,
      // se la tensione sale perche' in realta' c'e' l'USB, si torna alla modalita' continua)
      src = PSRC_BATTERY;
    }
    if (src != PSRC_UNKNOWN) g_learnUntilMs = 0;

    // A carica finita la tensione cala da sola per un'ora o due anche con il cavo collegato:
    // in quel periodo il calo lento non dice nulla
    if (!rtcState.soc.full || src != PSRC_USB) power.fullSinceMs = 0;
    else if (power.fullSinceMs == 0)           power.fullSinceMs = now ? now : 1;
    if (power.fullSinceMs != 0 && (uint32_t)(now - power.fullSinceMs) < BATT_FULL_SETTLE_MS) {
      power.longCount  = 0;
      power.lastLongMs = now;
    }

    // Andamento lungo: un campione ogni 10 minuti, 18 campioni = 3 ore
    if ((uint32_t)(now - power.lastLongMs) >= BATT_LONG_SAMPLE_MS) {
      power.lastLongMs = now;
      if (power.longCount == 18) {
        memmove(power.longRing, power.longRing + 1, sizeof(power.longRing) - sizeof(power.longRing[0]));
        power.longCount = 17;
      }
      power.longRing[power.longCount++] = power.mv;
      if (src != PSRC_BATTERY && power.dataLines != 1 && (declineOver(7, BATT_HOUR_DECLINE_MV) || declineOver(18, BATT_SLOW_DECLINE_MV))) {
        src = PSRC_BATTERY;
      }
    }
  }
#endif

  if (src != power.source) {
    power.plugBaseMv = 0;
    onPowerSourceChanged(power.source, src);
  }
  if (power.source == PSRC_BATTERY && power.mv < BATT_CRITICAL_MV && power.runMode == RUN_ECO && !power.critical) {
    power.critical       = true;
    sysState.needsRedraw = true;
    Serial.println("[PWR] Batteria esaurita!");
  }
}

// Calo costante sugli ultimi n campioni lunghi: confronta le medie dei primi e degli ultimi due
// (meno sensibile al rumore dell'ADC) e non deve mai esserci una risalita evidente.
bool declineOver(uint8_t n, uint16_t minDropMv) {
  if (power.longCount < n || n < 4) return false;
  uint8_t first = power.longCount - n;
  for (uint8_t i = first + 1; i < power.longCount; i++) {
    if (power.longRing[i] > power.longRing[i - 1] + 8) return false;
  }
  uint32_t startAvg = ((uint32_t)power.longRing[first] + power.longRing[first + 1]) / 2;
  uint32_t endAvg   = ((uint32_t)power.longRing[power.longCount - 1] + power.longRing[power.longCount - 2]) / 2;
  return startAvg >= endAvg + minDropMv;
}

void startChargeSplash() {
  if (!batteryPresent()) return;
  g_chargeSplashUntilMs = millis() + CHARGE_SPLASH_MS;
  if (g_chargeSplashUntilMs == 0) g_chargeSplashUntilMs = 1;
  sysState.needsRedraw = true;
}

// Fotogrammi dell'animazione: schermata "In carica" e icona nell'header durante la carica
void handleChargeAnimation() {
  uint32_t now = millis();
  if (chargeSplashActive() && (int32_t)(now - g_chargeSplashUntilMs) >= 0) {
    g_chargeSplashUntilMs = 0;
    sysState.needsRedraw  = true;
    return;
  }
  bool animating = chargeSplashActive() ||
                   (isCharging() && power.runMode == RUN_CONTINUOUS && otaUi.phase == OTA_PHASE_IDLE);
  static uint32_t lastFrame = 0;
  if (animating && (now / CHARGE_ANIM_FRAME_MS) != lastFrame) {
    lastFrame = now / CHARGE_ANIM_FRAME_MS;
    sysState.needsRedraw = true;
  }
}

bool isNightHour(int hour) {
  if (BATTERY_NIGHT_INTERVAL_MIN <= 0) return false;
  if (BATTERY_NIGHT_START_HOUR == BATTERY_NIGHT_END_HOUR) return false;
  if (BATTERY_NIGHT_START_HOUR > BATTERY_NIGHT_END_HOUR) {
    return hour >= BATTERY_NIGHT_START_HOUR || hour < BATTERY_NIGHT_END_HOUR;
  }
  return hour >= BATTERY_NIGHT_START_HOUR && hour < BATTERY_NIGHT_END_HOUR;
}

// Durata del prossimo sonno: intervallo base, notte, batteria bassa, Wi-Fi assente e
// allineamento al momento in cui la stazione pubblica i nuovi dati.
uint32_t computeSleepSeconds() {
  if (power.critical) return (uint32_t)BATT_CRITICAL_CHECK_MIN * 60UL;

  uint32_t base = (uint32_t)BATTERY_WAKE_INTERVAL_MIN * 60UL;
  struct tm ti;
  time_t nowEpoch = 0;
  bool timeOk = isSystemTimeValid(&ti, &nowEpoch);
  bool night  = timeOk && isNightHour(ti.tm_hour);
  if (night && (uint32_t)BATTERY_NIGHT_INTERVAL_MIN * 60UL > base) base = (uint32_t)BATTERY_NIGHT_INTERVAL_MIN * 60UL;
  if (power.source == PSRC_BATTERY && power.pct <= BATT_LOW_PCT) base *= 2;
  if (rtcState.wifiFailStreak >= 3 && base < 30UL * 60UL) base = 30UL * 60UL;

  uint32_t sleepSec = base;
#if BATTERY_SYNC_TO_STATION
  if (timeOk && stHealth.received && !stHealth.isStale && !stHealth.parseError &&
      stHealth.stationEpoch > 0 && stHealth.intervalMin > 0 && rtcState.wifiFailStreak == 0) {
    uint32_t period = (uint32_t)stHealth.intervalMin * 60UL;
    uint32_t minGap = (base > period / 2) ? base - period / 2 : 60UL;
    uint32_t next   = stHealth.stationEpoch + ECO_SYNC_MARGIN_SEC;
    uint32_t target = (uint32_t)nowEpoch + minGap;
    if (next < target) next += ((target - next + period - 1) / period) * period;
    uint32_t aligned = next - (uint32_t)nowEpoch;
    if (aligned >= 60UL && aligned <= base + period) sleepSec = aligned;
  }
#endif
  if (sleepSec < 60UL) sleepSec = 60UL;
  if (sleepSec > 6UL * 3600UL) sleepSec = 6UL * 3600UL;
  return sleepSec;
}

void configureWakeSources(uint32_t sleepSec) {
  esp_sleep_enable_timer_wakeup((uint64_t)sleepSec * 1000000ULL);

  // Tasti KEY e BOOT: risveglio quando uno dei due va a livello basso
  const uint64_t keyMask = (1ULL << BTN_KEY_PIN) | (1ULL << BTN_BOOT_PIN);
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);   // Pull-up attivi nel sonno
  esp_sleep_enable_ext1_wakeup(keyMask, ESP_EXT1_WAKEUP_ANY_LOW);
  rtc_gpio_pullup_en((gpio_num_t)BTN_KEY_PIN);
  rtc_gpio_pulldown_dis((gpio_num_t)BTN_KEY_PIN);
  rtc_gpio_pullup_en((gpio_num_t)BTN_BOOT_PIN);
  rtc_gpio_pulldown_dis((gpio_num_t)BTN_BOOT_PIN);

#if POWER_USB_SENSE_PIN >= 0
  // Collegando l'USB il display si risveglia subito e passa alla modalita' continua
  esp_sleep_enable_ext0_wakeup((gpio_num_t)POWER_USB_SENSE_PIN, 1);
  rtc_gpio_pullup_dis((gpio_num_t)POWER_USB_SENSE_PIN);
  rtc_gpio_pulldown_dis((gpio_num_t)POWER_USB_SENSE_PIN);
#endif
}

// Fine del risveglio: ultima schermata, stato su MQTT, radio spenta e deep sleep.
// Il pannello RLCD conserva l'immagine: CS e RST restano alti durante il sonno.
void enterDeepSleep(uint32_t sleepSec) {
  Serial.printf("[PWR] Deep sleep per %lu s (sveglio da %lu ms)\n",
                (unsigned long)sleepSec, (unsigned long)(millis() - g_wakeStartMs));

  // Il dato nella RTC memory deve essere quello mostrato
  if (!sysState.wifiConnected && WiFi.getMode() != WIFI_OFF) {
    if (rtcState.wifiFailStreak < 255) rtcState.wifiFailStreak++;
  }

  // 1. Schermata finale: sempre la pagina meteo
  if (otaUi.phase != OTA_PHASE_IDLE) otaUi.phase = OTA_PHASE_IDLE;
  g_otaWindowActive    = false;
  sysState.currentPage = PAGE_WEATHER;
  renderScreen();
  sysState.needsRedraw = false;

  // 2. Stato su MQTT e chiusura ordinata della rete
  if (mqttClient.connected()) {
    if (g_cmdClearPending) mqttClient.publish(MQTT_CMD_TOPIC, (const uint8_t*)"", 0, true);
    publishDisplayStatus(sleepSec);
    mqttClient.loop();
    delay(20);
    mqttClient.disconnect();
  }
  espClient.stop();
  if (g_ntpStartedThisBoot) {
    time_t nowEpoch = 0;
    if (isSystemTimeValid(nullptr, &nowEpoch)) rtcState.lastNtpEpoch = (uint32_t)nowEpoch;
  }
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  // 3. Riferimento per riconoscere la carica al prossimo risveglio: la minima tensione a riposo
  //    dei risvegli a batteria; appena entrati in risparmio, la tensione a radio spenta piu' un
  //    margine (dopo un periodo sotto carico la cella risale da sola di qualche mV)
  if (g_fromDeepSleep && power.source == PSRC_BATTERY &&
      rtcState.runMode == RUN_ECO && rtcState.powerSource == PSRC_BATTERY &&
      rtcState.refBattMv > 0 && g_bootRestMv > 0) {
    rtcState.refBattMv = (g_bootRestMv < rtcState.refBattMv) ? g_bootRestMv : rtcState.refBattMv;
  } else {
    delay(30);
    rtcState.refBattMv = readBatteryMv() + BATT_RELAX_MARGIN_MV;
  }
  rtcState.powerSource  = power.source;
  rtcState.runMode      = power.runMode;
  rtcState.lastSleepSec = sleepSec;
  updateBatterySession();
  // Medie mobili di veglia e sonno per il modello di consumo (~1/32 per ciclo)
  uint32_t awakeMs = (uint32_t)(millis() - g_wakeStartMs) + 250UL;   // + avvio dal deep sleep
  if (awakeMs > 60000UL) awakeMs = 60000UL;
  uint32_t sl = sleepSec > 65000UL ? 65000UL : sleepSec;
  rtcState.ecoAwakeMsAvg  = rtcState.ecoAwakeMsAvg  ? (uint16_t)((rtcState.ecoAwakeMsAvg  * 31UL + awakeMs) / 32UL) : (uint16_t)awakeMs;
  rtcState.ecoSleepSecAvg = rtcState.ecoSleepSecAvg ? (uint16_t)((rtcState.ecoSleepSecAvg * 31UL + sl) / 32UL) : (uint16_t)sl;
  rtcState.displayReady = 1;

  // 4. Pannello in Low Power Mode e linee di controllo bloccate a livello alto
  setLcdLowPowerMode(true);
  gpio_set_level((gpio_num_t)RLCD_CS_PIN, 1);
  gpio_set_level((gpio_num_t)RLCD_RST_PIN, 1);
  gpio_hold_en((gpio_num_t)RLCD_CS_PIN);
  gpio_hold_en((gpio_num_t)RLCD_RST_PIN);
  gpio_deep_sleep_hold_en();

  // 5. Attende il rilascio dei tasti (altrimenti il display si risveglierebbe subito)
  uint32_t t0 = millis();
  while ((digitalRead(BTN_KEY_PIN) == LOW || digitalRead(BTN_BOOT_PIN) == LOW) &&
         (uint32_t)(millis() - t0) < 5000UL) {
    esp_task_wdt_reset();
    delay(20);
  }

  configureWakeSources(sleepSec);
  rtcState.ulpArmed = 0;
#if ULP_PLUG_WAKE
  if (power.source == PSRC_BATTERY) {
    rtcState.ulpArmed = startUlpPlugMonitor(readBatteryMv()) ? 1 : 0;
    Serial.printf("[PWR] Sorveglianza del cavo nel sonno: %s\n", rtcState.ulpArmed ? "attiva" : "non disponibile");
  }
#endif
  Serial.flush();
  esp_deep_sleep_start();
}

// Decide quando tornare a dormire in modalita' risparmio energetico
void handleEcoSleep() {
  if (power.runMode != RUN_ECO) return;
  if (sysState.otaInProgress || otaUi.phase != OTA_PHASE_IDLE || g_otaWindowActive) return;

  uint32_t now = millis();
  if (g_interactive) {
    // Sveglio finche' l'utente usa i tasti (e almeno finche' il Wi-Fi ha avuto tempo di collegarsi)
    if ((uint32_t)(now - g_lastUserActivityMs) < (uint32_t)BATTERY_INTERACTIVE_SEC * 1000UL) return;
    if (!ecoWorkDone() && (uint32_t)(now - g_wakeStartMs) < ECO_MAX_AWAKE_MS) return;
  } else if (!ecoWorkDone() && (uint32_t)(now - g_wakeStartMs) < ECO_MAX_AWAKE_MS) {
    return;
  }
  enterDeepSleep(computeSleepSeconds());
}

// Risveglio "silenzioso": dati ricevuti (o attesa dei retained scaduta) e orario valido
bool ecoWorkDone() {
  if (power.critical) return true;
  if (!sysState.wifiConnected || !sysState.mqttConnected) return false;
  bool gotAll = g_rxWeatherThisWake && g_rxDiagThisWake;
  bool waited = g_mqttSubscribedMs != 0 && (uint32_t)(millis() - g_mqttSubscribedMs) >= ECO_RETAINED_WAIT_MS;
  if (!gotAll && !waited) return false;
  if (!isSystemTimeValid()) return false;   // Attende l'NTP (entro ECO_MAX_AWAKE_MS)
  return true;
}

// In risparmio, durante un risveglio senza tasti si disegna una volta sola prima del sonno
bool renderAllowedNow() {
  return power.runMode == RUN_CONTINUOUS || g_interactive || g_otaWindowActive ||
         otaUi.phase != OTA_PHASE_IDLE;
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
  g_wakeStartMs   = millis();
  g_resetReason   = esp_reset_reason();
  g_wakeCause     = esp_sleep_get_wakeup_cause();
  g_fromDeepSleep = (g_resetReason == ESP_RST_DEEPSLEEP);

  // Linee del pannello: prima il livello alto, poi si rilascia il blocco tenuto durante il sonno
  gpio_set_level((gpio_num_t)RLCD_CS_PIN, 1);
  gpio_set_level((gpio_num_t)RLCD_RST_PIN, 1);
  pinMode(RLCD_CS_PIN, OUTPUT);
  pinMode(RLCD_RST_PIN, OUTPUT);
  gpio_hold_dis((gpio_num_t)RLCD_CS_PIN);
  gpio_hold_dis((gpio_num_t)RLCD_RST_PIN);
  gpio_deep_sleep_hold_dis();
  if (g_fromDeepSleep) {
    rtc_gpio_deinit((gpio_num_t)BTN_KEY_PIN);
    rtc_gpio_deinit((gpio_num_t)BTN_BOOT_PIN);
#if POWER_USB_SENSE_PIN >= 0
    rtc_gpio_deinit((gpio_num_t)POWER_USB_SENSE_PIN);
#endif
  }

#if ULP_PLUG_WAKE
  ulp_timer_stop();                               // Da svegli l'ADC serve al firmware
#endif
  initRtcState();
  if (g_fromDeepSleep) rtcState.wakeCount++;

  Serial.begin(115200);
  if (!g_fromDeepSleep) {
    // Attesa del monitor seriale solo all'avvio: a ogni risveglio costerebbe 1,2 s di batteria
    uint32_t t0 = millis();
    while (!Serial && (uint32_t)(millis() - t0) < 1200UL) {
      yield();
    }
  }

  pinMode(BTN_KEY_PIN,  INPUT_PULLUP);
  pinMode(BTN_BOOT_PIN, INPUT_PULLUP);
#if POWER_USB_SENSE_PIN >= 0
  pinMode(POWER_USB_SENSE_PIN, INPUT);
#endif

  // Fuso orario subito: l'orologio interno prosegue durante il deep sleep
  setenv("TZ", NTP_TIMEZONE, 1);
  tzset();

  // Batteria misurata prima di accendere la radio (tensione a riposo)
  initPowerSource();
  // USB rilevata al risveglio dal risparmio (o all'avvio): schermata "In carica"
  if (power.source == PSRC_USB) startChargeSplash();

  uint32_t macLow = (uint32_t)(ESP.getEfuseMac() & 0xFFFFFFFFULL);
  snprintf(g_mqttClientId, sizeof(g_mqttClientId), "%s_%08lX",
           MQTT_CLIENT_PREFIX, (unsigned long)macLow);

  // Ultimi dati noti dalla RTC memory (ridisegno immediato anche senza rete)
  restoreFromRtc();

  bool keepImage = g_fromDeepSleep && rtcState.displayReady &&
                   rtcState.wakesSinceFullInit < ECO_FULL_DISPLAY_INIT_WAKES;
  initDisplayHardware(keepImage);

  bool keyWake = g_fromDeepSleep && (g_wakeCause == ESP_SLEEP_WAKEUP_EXT1);
  if (keyWake) {
    // La pressione che ha risvegliato il display vale come "pagina successiva"
    noteUserActivity();
    markWakeButton(btnKey);
    markWakeButton(btnBoot);
    switchToPage(PAGE_DIAGNOSTICS);
  }

  if (power.critical) {
    // Batteria esaurita: niente Wi-Fi, solo l'avviso a schermo e un nuovo controllo piu' tardi
    Serial.println("[PWR] Batteria esaurita: Wi-Fi non avviato");
    enterDeepSleep(computeSleepSeconds());
    return;
  }

  if (renderAllowedNow()) {
    renderScreen();
    sysState.needsRedraw = false;
  }

  startWifi();

  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setKeepAlive(60);
  mqttClient.setSocketTimeout(3);
  mqttClient.setBufferSize(MQTT_MAX_PAYLOAD + 128);
  mqttClient.setCallback(onMqttMessage);

  initHardwareWatchdog();
  resetPowerHistory();
  Serial.printf("[PWR] CPU %lu MHz | WiFi modem sleep %s | RLCD %s | Avvio: %s\n",
                (unsigned long)getCpuFrequencyMhz(),
                POWER_WIFI_MODEM_SLEEP ? "ON" : "OFF",
                g_lcdLowPower ? "Low Power Mode" : "High Power Mode",
                !g_fromDeepSleep ? "reset" : keyWake ? "tasto" :
                (g_wakeCause == ESP_SLEEP_WAKEUP_EXT0) ? "USB" :
                (g_wakeCause == ESP_SLEEP_WAKEUP_ULP) ? "ULP" : "timer");
}

void loop() {
  esp_task_wdt_reset();

  pollButton(btnKey);
  pollButton(btnBoot);
  handlePage2AutoReturn();

  handleWiFiAndNtp();
  handleMqtt();
  handleMaintenanceAndWatchdogs();
  handlePlugDetection();
  handleBatterySampling();

  handleOtaErrorScreen();
  handleOtaWindow();
  handleChargeAnimation();

  if (sysState.needsRedraw && renderAllowedNow()) {
    sysState.needsRedraw = false;
    renderScreen();
  }

  handleEcoSleep();

  delay(POWER_LOOP_DELAY_MS);
}
