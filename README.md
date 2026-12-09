# WStation-Display

Firmware per **Waveshare ESP32-S3-RLCD-4.2** che mostra i dati della stazione meteo [WStation](https://github.com/4n3s1-2525/WStation) ricevuti via MQTT.

## Pagine (tasto KEY o BOOT per cambiare pagina, pressione lunga 2 s = refresh display)

1. **Meteo**: temperatura, punto di rugiada, umidità, pressione, pioggia di sessione e giornaliera.
2. **Stato stazione**: 10 moduli con badge `OK` / `AVV` / `ERR` / `STBY` / `OFF` / `--`:
   SHT35, BMP280, RTC (incl. batteria tampone), Ethernet, WiFi, NTP, Blynk, PWSWeather, pluviometro, report MQTT.
3. **Dettagli**: rete e IP della stazione, firmware, causa ultimo riavvio e risveglio, cicli, riavvii anti-blocco,
   report persi, durata veglia, RAM, temperatura scheda, campioni sensori, elenco errori/avvisi e diagnostica del display.

Dalle pagine 2 e 3 il display torna automaticamente alla pagina meteo dopo 60 s.

## Topic MQTT

| Topic | Contenuto |
| :--- | :--- |
| `MQTT_WEATHER_TOPIC` | Dati meteo JSON della stazione (`mqtt_topic_data`) |
| `MQTT_ERROR_TOPIC` | Report diagnostico della stazione (`mqtt_topic_error`, default `wstation/error`) |

Il display è compatibile sia con il report esteso (WStation **>= 0.5.0**) sia con quello storico a 6 chiavi.
Un report più vecchio di 3 cicli di lettura (minimo 35 minuti) viene segnalato come **"Diag non aggiornata"**,
anche se ricevuto come messaggio *retained* all'avvio (viene usato il timestamp `ts` della stazione).

## Risparmio energetico

Il pannello RLCD è riflettivo (niente retroilluminazione né touch), quindi il risparmio agisce su CPU, Wi-Fi e controller del display.
Ogni tecnica si regola con un `#define` in testa al file `.ino`:

| Parametro | Default | Effetto |
| :--- | :--- | :--- |
| `POWER_CPU_FREQ_MHZ` | `80` | Frequenza CPU (80/160/240 MHz). 240 = comportamento precedente. |
| `POWER_WIFI_MODEM_SLEEP` | `1` | Wi-Fi in modem sleep tra i beacon dell'access point. `0` = radio sempre accesa. |
| `POWER_LCD_LOW_POWER_MODE` | `1` | Controller ST7305 in Low Power Mode (refresh 1 Hz invece di 32 Hz). Un cambio pagina può comparire con ~1 s di ritardo. |
| `POWER_LOOP_DELAY_MS` | `20` | Pausa a fine `loop()` (prima 5 ms). |

Durante un aggiornamento OTA il modem sleep viene sospeso e il pannello torna in High Power Mode; entrambi vengono ripristinati
alla chiusura della schermata di errore (dopo un OTA riuscito il display si riavvia). Lo stato attuale è visibile nella pagina 3.
