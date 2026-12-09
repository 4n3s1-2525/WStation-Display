# WStation-Display

Firmware Arduino per il display **Waveshare ESP32-S3-RLCD-4.2** che mostra in tempo reale i dati e lo stato della stazione meteo [WStation](https://github.com/4n3s1-2525/WStation), ricevuti via MQTT.

Il pannello è un LCD riflettivo (RLCD) monocromatico da 4,2" a 400×300 pixel: si legge bene alla luce ambiente, senza retroilluminazione, ed è pensato per restare acceso 24/7 con consumi ridotti.

## Funzioni

- **Pagina meteo**: temperatura, punto di rugiada, umidità, pressione, pioggia di sessione e giornaliera, con ora locale sincronizzata via NTP. I valori fuori range vengono scartati e i dati più vecchi di 35 minuti sono segnalati come non aggiornati.
- **Pagina stato stazione**: 10 moduli con badge `OK` / `AVV` / `ERR` / `STBY` / `OFF` / `--`: SHT35, BMP280, RTC (con batteria tampone), Ethernet, Wi-Fi, NTP, Blynk, PWSWeather, pluviometro e report MQTT.
- **Pagina dettagli**: rete e IP della stazione, versione firmware, causa dell'ultimo riavvio e del risveglio, cicli, riavvii anti-blocco, report persi, durata della veglia, RAM libera, temperatura della scheda, campioni dei sensori, elenco di errori e avvisi, più la diagnostica del display stesso.
- **Aggiornamento OTA a schermo intero**: aggiornamento via Wi-Fi da Arduino IDE (ArduinoOTA con password e mDNS). Durante il trasferimento il display mostra percentuale, barra di avanzamento, KB ricevuti, velocità, tempo trascorso ed esito; in caso di errore la causa resta a schermo per 10 secondi (un tasto la chiude subito).
- **Risparmio energetico**: CPU a 80 MHz, Wi-Fi in modem sleep e controller del pannello in Low Power Mode, sospesi automaticamente durante l'OTA.
- **Affidabilità 24/7**: watchdog hardware, riconnessione automatica di Wi-Fi e MQTT, riavvio dopo troppi tentativi Wi-Fi falliti, reinizializzazione preventiva del display ogni 24 ore, nessuna allocazione dinamica di `String`.

### Tasti

| Azione | Effetto |
| :--- | :--- |
| Pressione breve di **KEY** o **BOOT** | Pagina successiva |
| Pressione lunga (2 s) | Refresh completo del display |

Dalle pagine 2 e 3 il display torna da solo alla pagina meteo dopo 60 secondi.

## Hardware

- [Waveshare ESP32-S3-RLCD-4.2](https://www.waveshare.com/wiki/ESP32-S3-RLCD-4.2) (ESP32-S3, pannello RLCD 400×300 con controller ST7305).
- Alimentazione via USB-C.
- Una stazione [WStation](https://github.com/4n3s1-2525/WStation) e un broker MQTT raggiungibili sulla stessa rete (per esempio Mosquitto di Home Assistant).

Pin usati (già cablati sulla scheda): SPI del display SCK 11, MOSI 12, DC 5, CS 40, RST 41, TE 6; tasti KEY 18 e BOOT 0.

## Dipendenze

| Componente | Note |
| :--- | :--- |
| [Arduino IDE](https://www.arduino.cc/en/software) 2.x o arduino-cli | |
| Core [esp32 di Espressif](https://github.com/espressif/arduino-esp32) | Compatibile con le versioni 2.x e 3.x. Scheda: *ESP32S3 Dev Module*. |
| [U8g2](https://github.com/olikraus/u8g2) | Serve una versione con il driver `U8G2_ST7305_300X400_F_4W_HW_SPI`. |
| [PubSubClient](https://github.com/knolleary/pubsubclient) | Client MQTT. |
| [ArduinoJson](https://arduinojson.org/) 7.x | Parsing dei messaggi della stazione. |

`WiFi`, `ESPmDNS`, `ArduinoOTA` e `Update` sono inclusi nel core esp32.

## Configurazione

1. Copia `WStation-Display/secrets.example.h` in `WStation-Display/secrets.h` e inserisci le tue credenziali:

   ```cpp
   #define SECRET_WIFI_SSID     "la-tua-rete"
   #define SECRET_WIFI_PASS     "password-wifi"
   #define SECRET_MQTT_SERVER   "192.168.1.100"
   #define SECRET_MQTT_PORT     1883
   #define SECRET_MQTT_USER     ""   // vuoto se il broker non richiede autenticazione
   #define SECRET_MQTT_PASS     ""
   #define SECRET_OTA_PASSWORD  "una-password-robusta"
   ```

   `secrets.h` è escluso da git tramite `.gitignore`, quindi le tue password non finiscono nel repository. Se il file manca, lo sketch compila comunque con i segnaposto e mostra un avviso.

2. Se serve, modifica le altre impostazioni nella sezione *1. CONFIGURAZIONE UTENTE* di `WStation-Display.ino`:

   | Parametro | Default | Descrizione |
   | :--- | :--- | :--- |
   | `MQTT_WEATHER_TOPIC` | `wstation/data` | Topic dei dati meteo |
   | `MQTT_ERROR_TOPIC` | `wstation/error` | Topic del report diagnostico |
   | `OTA_HOSTNAME` | `wdisplay-rlcd` | Nome mDNS per l'OTA (`wdisplay-rlcd.local`) |
   | `NTP_TIMEZONE` | Italia (CET/CEST) | Fuso orario in formato POSIX |
   | `NTP_SERVER_1` / `NTP_SERVER_2` | `pool.ntp.org` / `time.inrim.it` | Server NTP |

3. In Arduino IDE seleziona *ESP32S3 Dev Module*, collega la scheda via USB e carica lo sketch. I caricamenti successivi possono avvenire via OTA da *Strumenti → Porta → wdisplay-rlcd.local*.

Il monitor seriale (115200 baud) mostra i messaggi di avvio, connessione e diagnostica.

## Compatibilità con WStation

Il display è pensato per [WStation](https://github.com/4n3s1-2525/WStation) **v0.5.0** e usa i suoi due topic MQTT, pubblicati come messaggi *retained*:

| Topic | Impostazione in WStation | Contenuto |
| :--- | :--- | :--- |
| `wstation/data` | `mqtt_topic_data` | Dati meteo JSON: `temperature`, `humidity`, `dewpoint`, `pressure`, `watermm`, `watermmdaily` |
| `wstation/error` | `mqtt_topic_error` | Report diagnostico: stato dei moduli (`shtstatus`, `bmpstatus`, `rtcstatus`, ...), contatori, rete, firmware e timestamp `ts` |

Se in WStation hai cambiato i nomi dei topic, aggiorna `MQTT_WEATHER_TOPIC` e `MQTT_ERROR_TOPIC` di conseguenza.

Il display legge sia il report esteso introdotto in WStation **0.5.0** sia quello storico a 6 chiavi delle versioni precedenti; con il report storico i campi in più non vengono mostrati. Un report più vecchio di tre cicli di lettura della stazione (minimo 35 minuti) viene segnalato come **"Diag non aggiornata"**, anche quando arriva come messaggio *retained* all'avvio, perché il display usa il timestamp `ts` della stazione.

## Risparmio energetico

Il pannello RLCD non ha retroilluminazione né touch, quindi il risparmio agisce su CPU, Wi-Fi e controller del display. Ogni tecnica si regola con un `#define` in testa al file `.ino`:

| Parametro | Default | Effetto |
| :--- | :--- | :--- |
| `POWER_CPU_FREQ_MHZ` | `80` | Frequenza CPU (80/160/240 MHz). 80 MHz è il minimo che mantiene attivo il Wi-Fi. |
| `POWER_WIFI_MODEM_SLEEP` | `1` | Wi-Fi in modem sleep tra i beacon dell'access point. `0` = radio sempre accesa. |
| `POWER_LCD_LOW_POWER_MODE` | `1` | Controller ST7305 in Low Power Mode (refresh a 1 Hz invece di 32 Hz). Un cambio pagina può comparire con circa 1 s di ritardo. |
| `POWER_LOOP_DELAY_MS` | `20` | Pausa a fine `loop()`; i tasti restano reattivi. |

Durante un aggiornamento OTA il modem sleep viene sospeso e il pannello torna in High Power Mode; entrambi vengono ripristinati alla chiusura della schermata di errore (dopo un OTA riuscito il display si riavvia). Lo stato attuale è visibile nella pagina 3.

## Sicurezza

- Non pubblicare mai `secrets.h`: è già escluso da `.gitignore`.
- Imposta sempre una `SECRET_OTA_PASSWORD` robusta: chiunque sulla rete locale potrebbe altrimenti caricare un firmware sul display.
- Il traffico MQTT non è cifrato: usa il display solo su una rete locale fidata.

## Licenza

Distribuito con licenza [MIT](LICENSE).
