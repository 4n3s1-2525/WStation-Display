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
