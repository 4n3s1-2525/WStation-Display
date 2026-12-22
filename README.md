# WStation-Display

Firmware Arduino per il display **Waveshare ESP32-S3-RLCD-4.2** che mostra in tempo reale i dati e lo stato della stazione meteo [WStation](https://github.com/4n3s1-2525/WStation), ricevuti via MQTT.

Il pannello è un LCD riflettivo (RLCD) monocromatico da 4,2" a 400×300 pixel: si legge bene alla luce ambiente, senza retroilluminazione, ed è pensato per restare acceso 24/7 con consumi ridotti. Può funzionare anche con la sola batteria 18650 della scheda, in modalità risparmio energetico.

## Funzioni

- **Frecce di tendenza**: nella barra del titolo di temperatura (variazione nell'ultima ora, °C/h) e pressione (tendenza barometrica delle ultime 3 ore, hPa/3h). Freccia orizzontale = stabile, singola = in salita/discesa, doppia = variazione rapida. Compaiono dopo 30 minuti (temperatura) e 1 ora (pressione) di dati.
- **Pagina meteo**: temperatura, punto di rugiada, umidità, pressione, pioggia di sessione e giornaliera, con ora locale sincronizzata via NTP. I valori fuori range vengono scartati e i dati più vecchi di 35 minuti sono segnalati come non aggiornati.
- **Pagina stato stazione**: 10 moduli con badge `OK` / `AVV` / `ERR` / `STBY` / `OFF` / `--`: SHT35, BMP280, RTC (con batteria tampone), Ethernet, Wi-Fi, NTP, Blynk, PWSWeather, pluviometro e report MQTT.
- **Pagina dettagli**: rete e IP della stazione, versione firmware, causa dell'ultimo riavvio e del risveglio, cicli, riavvii anti-blocco, report persi, durata della veglia, RAM libera, temperatura della scheda, campioni dei sensori, elenco di errori e avvisi, più la diagnostica del display stesso.
- **Aggiornamento OTA a schermo intero**: aggiornamento via Wi-Fi da Arduino IDE (ArduinoOTA con password e mDNS). Durante il trasferimento il display mostra percentuale, barra di avanzamento, KB ricevuti, velocità, tempo trascorso ed esito; in caso di errore la causa resta a schermo per 10 secondi (un tasto la chiude subito).
- **Risparmio energetico**: CPU a 80 MHz, Wi-Fi in modem sleep e controller del pannello in Low Power Mode, sospesi automaticamente durante l'OTA.
- **Batteria**: icona con percentuale nell'header (fulmine quando è collegata l'USB, riempimento animato mentre la cella è in carica), schermata "In carica" con batteria animata per 6 secondi quando si collega l'USB, tensione, alimentazione e autonomia residua stimata nella pagina 3, avviso "Batteria scarica" e schermata "Batteria esaurita" che protegge la cella.
- **Modalità risparmio a batteria**: senza USB il display dorme in deep sleep e si risveglia solo per aggiornare i dati (allineato al ciclo della stazione); il pannello continua a mostrare l'ultima schermata mentre dorme. Vedi [Batteria e modalità risparmio](#batteria-e-modalità-risparmio).
- **OTA anche a batteria**: finestra di aggiornamento di 10 minuti aperta tenendo premuto un tasto per 5 secondi o con il comando MQTT `ota`.
- **Stato su MQTT**: batteria, alimentazione e modalità pubblicate su `wdisplay/status`, pronte per Home Assistant.
- **Affidabilità 24/7**: watchdog hardware, riconnessione automatica di Wi-Fi e MQTT, riavvio dopo troppi tentativi Wi-Fi falliti, reinizializzazione preventiva del display ogni 24 ore, nessuna allocazione dinamica di `String`.

### Tasti

| Azione | Effetto |
| :--- | :--- |
| Pressione breve di **KEY** o **BOOT** | Pagina successiva (a batteria risveglia il display e mostra la pagina 2) |
| Tasto tenuto premuto | Dopo 1 s compare il conto alla rovescia verso la finestra OTA |
| Rilascio tra 2 e 5 s | Refresh completo del display |
| Pressione molto lunga (5 s) | Apre la finestra OTA per 10 minuti (un tasto la chiude) |

> Usa sempre **KEY** o **BOOT**. Il tasto **PWR** non è gestito dal firmware: per progetto della scheda una pressione lunga di PWR spegne il display (e lo fa ripartire se è collegata l'USB).

Dalle pagine 2 e 3 il display torna da solo alla pagina meteo dopo 60 secondi. A batteria, 60 secondi dopo l'ultimo tasto torna a dormire.

## Hardware

- [Waveshare ESP32-S3-RLCD-4.2](https://www.waveshare.com/wiki/ESP32-S3-RLCD-4.2) (ESP32-S3, pannello RLCD 400×300 con controller ST7305).
- Alimentazione via USB-C e/o batteria Li-ion 18650 nel portabatteria della scheda (la scheda la ricarica dall'USB).
- Una stazione [WStation](https://github.com/4n3s1-2525/WStation) e un broker MQTT raggiungibili sulla stessa rete (per esempio Mosquitto di Home Assistant).

Pin usati (già cablati sulla scheda): SPI del display SCK 11, MOSI 12, DC 5, CS 40, RST 41, TE 6; tasti KEY 18 e BOOT 0; tensione batteria BAT_ADC 4 (partitore 1:3). Opzionale: GPIO 17 per il rilevamento dell'USB (vedi sotto).

## Dipendenze

| Componente | Note |
| :--- | :--- |
| [Arduino IDE](https://www.arduino.cc/en/software) 2.x o arduino-cli | |
| Core [esp32 di Espressif](https://github.com/espressif/arduino-esp32) | Compatibile con le versioni 2.x e 3.x (verificato con 2.0.17 e 3.1.3). Scheda: *ESP32S3 Dev Module*. |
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
   | `MQTT_STATUS_TOPIC` / `MQTT_CMD_TOPIC` | `wdisplay/status` / `wdisplay/cmd` | Stato pubblicato dal display e comandi ricevuti |
   | `STATIC_IP` (+ gateway, subnet, DNS) | `""` (DHCP) | IP statico: a batteria accorcia ogni risveglio |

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

## Batteria e modalità risparmio

La scheda ha un portabatteria 18650 con caricatore integrato e misura la tensione della cella su GPIO 4 tramite un partitore 1:3. Il firmware la legge, stima la percentuale e la mostra nell'header (icona + percentuale, con un fulmine quando c'è l'USB). Nella pagina 3 trovi tensione, alimentazione e modalità.

### Come viene calcolata la percentuale

- **A batteria** usa la tensione a riposo e la curva di una 18650 NMC/NCA (media delle curve pubblicate per LG M50 e per una cella NCA), con 0% a 3,30 V e 100% a 4,18 V. Una cella di altro tipo può scostarsi di diversi punti.
- **In carica** la tensione letta è più alta di quella vera, perché il caricatore spinge corrente nella cella. Il display misura il gradino nel momento in cui colleghi il cavo e lo sottrae, quindi la percentuale parte dal valore che c'era prima e sale gradualmente. Vicino a 4,2 V la tensione non dice più nulla e l'avanzamento è stimato con il tempo; il 100% compare solo a carica finita.
- **Appena staccato il cavo** la tensione resta gonfia per un po': la percentuale rimane ferma e poi segue la cella man mano che si assesta.

Se accendi il display da spento con il cavo già collegato, il gradino non si può misurare e la prima percentuale è approssimativa (`BATT_CHARGE_OFFSET_MV`).

### Autonomia residua

A batteria la pagina 3 mostra l'autonomia rimasta (`~20 h`, `~12 g`, `~3 mesi`):

- **stima**: all'inizio viene calcolata da un modello di consumo, con la durata media reale di risvegli e sonni e le correnti `POWER_AWAKE_CURRENT_MA` (90 mA da sveglio) e `POWER_SLEEP_CURRENT_UA` (500 µA in deep sleep, da misurare), sulla capacità `BATT_CAPACITY_MAH` (3000 mAh);
- **misurata**: la misura parte 2 ore dopo il passaggio a batteria (prima la cella appena carica perde qualche decina di mV per assestamento, che falserebbe il calcolo); dopo altre 12 ore e un calo di 5 punti percentuali usa il consumo osservato, che è più affidabile.

Con l'alimentazione ancora "da rilevare" o in modalità sempre accesa l'autonomia non viene mostrata.

Il valore è pubblicato anche su MQTT (`autonomy_h`, `autonomy_src`). Se misuri la corrente in sonno con un multimetro, aggiorna `POWER_SLEEP_CURRENT_UA` per una stima iniziale più precisa.

### Come funziona a batteria

Quando il display capisce di essere alimentato solo dalla batteria entra in **modalità risparmio**:

1. Si risveglia dal deep sleep ogni 10 minuti, **allineato al momento in cui la stazione pubblica i dati** (usa `ts` e `interval` del report diagnostico, più 40 s di margine), così mostra sempre dati appena arrivati.
2. Misura la batteria a radio spenta, si collega al Wi-Fi riusando canale, BSSID e indirizzo IP del DHCP memorizzati (niente scansione e niente DHCP; l'indirizzo si rinnova ogni 4 ore), con potenza di trasmissione ridotta se il segnale è forte, legge i messaggi *retained* di MQTT, ridisegna la pagina meteo, pubblica il suo stato e torna a dormire. Un risveglio dura in genere 2-4 secondi.
3. **Il pannello conserva l'immagine durante il sonno**: le linee CS e RST restano bloccate a livello alto e il controller resta in Low Power Mode, quindi la schermata non si spegne e non lampeggia al risveglio. Una volta al giorno il pannello viene reinizializzato completamente.
4. Gli ultimi dati ricevuti restano nella RTC memory: se al risveglio il Wi-Fi non c'è, il display ridisegna comunque i dati con l'orario corretto e l'avviso "WiFi ESP assente".

Strategie aggiuntive applicate solo a batteria:

| Strategia | Effetto |
| :--- | :--- |
| Niente attesa del monitor seriale al risveglio | 1,2 s di veglia in meno a ogni ciclo |
| NTP solo una volta all'ora | L'orologio interno prosegue durante il deep sleep |
| OTA e mDNS spenti, tranne nella finestra OTA | Risveglio più breve |
| Notte (23-6) ogni 30 minuti | `BATTERY_NIGHT_INTERVAL_MIN`, 0 per disattivarla |
| Batteria sotto il 20%: intervallo raddoppiato | `BATT_LOW_PCT` |
| Wi-Fi assente per 3 risvegli di fila: ogni 30 minuti | Non consuma la batteria a vuoto se l'access point è spento |
| Batteria sotto 3,30 V: Wi-Fi spento | Schermata "Batteria esaurita" e nuovo controllo ogni 60 minuti, per non scaricare troppo la cella |

Premendo un tasto il display si risveglia subito (mostra la pagina 2), resta navigabile per 60 secondi dall'ultimo tasto e poi torna a dormire sulla pagina meteo.

**Autonomia (stima da verificare).** Sempre acceso il display assorbe circa 35-40 mA: con una 18650 da 3000 mAh dura 3-4 giorni. In modalità risparmio la parte Wi-Fi costa circa 10 mAh al giorno; il resto dipende dalla corrente della scheda in deep sleep (regolatore, caricatore, sensori, pannello), che non è documentata. Con 0,5 mA in sonno l'autonomia sarebbe di circa 3-4 mesi. Il dato reale si ottiene misurando la corrente in sonno con un multimetro.

### Batteria non inserita

Se il display è alimentato solo dal cavo, senza cella nel portabatteria, la linea della batteria resta "scoperta" e la tensione letta oscilla di centinaia di mV. Il firmware misura questa oscillazione (80 letture in ~15 ms) e i salti tra una lettura e l'altra: oltre 250 mV considera la batteria assente, nasconde l'icona (resta "⚡ USB" nell'header) e in pagina 3 scrive "Batteria: non rilevata". Quando si inserisce una cella la lettura si stabilizza e dopo circa un minuto l'icona ricompare. Il valore misurato è pubblicato su MQTT come `batt_ripple_mv`.

### Rilevamento dell'USB

La scheda non collega a nessun pin la presenza dell'USB, quindi ci sono due possibilità.

**Senza modifiche (default, `POWER_USB_SENSE_PIN -1`)**: il firmware lo capisce da questi segnali.

- **Gradino di tensione**: collegando il cavo la tensione della cella sale di colpo, staccandolo scende. Da sveglio il display la controlla ogni 0,5 s e reagisce in circa 2 secondi.
- **Durante il deep sleep** la controlla il coprocessore ULP, sempre ogni 0,5 s, e risveglia il display appena vede il gradino: non serve premere un tasto. Richiede il core esp32 3.x (`POWER_ULP_PLUG_WAKE`).
- **Linee dati USB** (`POWER_USB_DATA_DETECT`, core 3.x): da sveglio riconosce un PC, o un caricatore che unisce D+ e D-. Serve a cella carica, quando il gradino è troppo piccolo.
- **Segni lenti**, se gli altri mancano: tensione tenuta a 4,18 V o in salita = USB; calo costante (20 mV in un'ora o 15 mV in 3 ore) = batteria. All'accensione da spento osserva la tensione per 3 minuti.

Limite: con la cella già piena il caricatore quasi non lavora e il gradino non c'è. Se il caricatore o il cavo non hanno le linee dati, lo stacco può essere riconosciuto dopo un'ora o più, e un cavo collegato durante il sonno può non essere visto finché la carica non riparte. Per avere una risposta esatta anche in quel caso serve il partitore.

**Con il partitore su GPIO 17 (consigliato)**: rilevamento esatto e immediato, e collegando l'USB il display si risveglia subito.

```
VBUS (5 V dell'USB) ──[100 kΩ]──┬── GPIO 17 (connettore di espansione)
                                └──[100 kΩ]── GND
```

Con l'USB il pin legge 2,5 V (livello alto), a batteria 0 V. Il punto VBUS deve essere a 0 V quando la scheda va a batteria: verificalo con il tester prima di collegare il GPIO (non usare un'uscita 5 V generata dalla batteria). Il partitore consuma circa 25 µA solo quando l'USB è collegata. Poi imposta `#define POWER_USB_SENSE_PIN 17`.

### Aggiornare via OTA a batteria

In risparmio il display è spento quasi sempre, quindi Arduino IDE non lo vede. Per aggiornarlo:

- **Tasto**: tieni premuto KEY o BOOT (non PWR, che spegne la scheda) per 5 secondi. Dopo 1 secondo compare "TASTO PREMUTO" con il conto alla rovescia; allo zero si apre la schermata "PRONTO PER L'OTA" con conto alla rovescia di 10 minuti, nome mDNS e IP; la radio resta accesa e la porta `wdisplay-rlcd.local` compare in *Strumenti → Porta*. La finestra si allunga da sola durante il trasferimento; un tasto la chiude.
- **Da remoto**: pubblica `ota` (retained) sul topic `wdisplay/cmd`. Al risveglio successivo (entro 10 minuti, 30 di notte) il display apre la finestra e cancella il comando.
- **Con l'USB collegata** l'OTA funziona sempre, come prima.

Il compromesso: un OTA a batteria non è istantaneo (serve il tasto o fino a un ciclo di attesa), ma il display non resta acceso a vuoto in attesa di aggiornamenti. Con la batteria sotto il 20% la schermata consiglia di collegare l'USB prima di aggiornare.

### Stato su MQTT e Home Assistant

Il display pubblica (retained) su `wdisplay/status` un JSON come questo, a ogni risveglio o ogni 5 minuti se sempre acceso:

```json
{"fw":"1.2.0","batt_v":3.89,"batt_pct":64,"batt_present":true,"charging":false,"power":"battery","mode":"eco",
 "low_battery":false,"ota_window":false,"autonomy_h":1968,"autonomy_src":"estimated",
 "rssi":-58,"wakes":120,"next_wake_s":580,"uptime_s":3}
```

`power` vale `battery`, `usb`, `usb_no_battery` o `unknown`; `mode` vale `eco` o `continuous`; `charge_step_mv` è il gradino di tensione misurato collegando il cavo (0 = mai misurato). Esempio per Home Assistant (`configuration.yaml`):

```yaml
mqtt:
  sensor:
    - name: "Display meteo batteria"
      state_topic: "wdisplay/status"
      value_template: "{{ value_json.batt_pct }}"
      unit_of_measurement: "%"
      device_class: battery
    - name: "Display meteo tensione batteria"
      state_topic: "wdisplay/status"
      value_template: "{{ value_json.batt_v }}"
      unit_of_measurement: "V"
      device_class: voltage
    - name: "Display meteo autonomia"
      state_topic: "wdisplay/status"
      value_template: "{{ value_json.autonomy_h }}"
      unit_of_measurement: "h"
      device_class: duration
    - name: "Display meteo alimentazione"
      state_topic: "wdisplay/status"
      value_template: "{{ value_json.power }}"
  button:
    - name: "Display meteo: apri finestra OTA"
      command_topic: "wdisplay/cmd"
      payload_press: "ota"
      retain: true
```

### Impostazioni

| Parametro | Default | Descrizione |
| :--- | :--- | :--- |
| `POWER_MODE_POLICY` | `0` | `0` automatica, `1` sempre acceso (come prima), `2` sempre in risparmio (anche con l'USB) |
| `POWER_USB_SENSE_PIN` | `-1` | GPIO del partitore da VBUS, `-1` se non montato |
| `POWER_ULP_PLUG_WAKE` | `1` | Risveglio immediato quando si collega il cavo durante il sonno (core 3.x) |
| `POWER_USB_DATA_DETECT` | `1` | Riconosce il cavo anche dalle linee dati USB (core 3.x) |
| `BATTERY_WAKE_INTERVAL_MIN` | `10` | Intervallo tra i risvegli a batteria |
| `BATTERY_NIGHT_INTERVAL_MIN` | `30` | Intervallo di notte, `0` per disattivare |
| `BATTERY_NIGHT_START_HOUR` / `END_HOUR` | `23` / `6` | Fascia notturna in ora locale |
| `BATTERY_SYNC_TO_STATION` | `1` | Allinea i risvegli alla pubblicazione della stazione |
| `BATTERY_IP_CACHE` / `BATTERY_IP_CACHE_HOURS` | `1` / `4` | Riusa l'indirizzo dato dal DHCP e lo rinnova ogni 4 ore (se la connessione fallisce torna subito al DHCP) |
| `BATTERY_LOW_TX_POWER` / `BATTERY_LOW_TX_RSSI_DBM` | `1` / `-60` | Trasmette a 11 dBm invece di 19,5 quando l'ultimo segnale era almeno -60 dBm (piena potenza se la connessione fallisce e durante l'OTA) |
| `BATTERY_INTERACTIVE_SEC` | `60` | Quanto resta sveglio dopo un tasto |
| `OTA_WINDOW_MIN` | `10` | Durata della finestra OTA |
| `BATT_LOW_PCT` / `BATT_ALERT_PCT` | `20` / `10` | Soglie per diradare i risvegli e per l'avviso nell'header |
| `BATT_CRITICAL_MV` | `3300` | Sotto questa tensione: Wi-Fi spento e schermata "Batteria esaurita" |
| `BATT_CALIBRATION` | `1.000` | Correzione della lettura: tensione del multimetro / tensione mostrata |
| `BATT_CHARGE_OFFSET_MV` | `180` | Tensione in più durante la carica, usata finché il display non l'ha misurata |
| `BATT_CHARGE_MAX_PCT_H` | `50` | Velocità massima con cui sale la percentuale in carica (%/ora) |
| `BATT_CAPACITY_MAH` | `3000` | Capacità della cella, per la stima dell'autonomia |
| `POWER_SLEEP_CURRENT_UA` / `POWER_AWAKE_CURRENT_MA` / `POWER_CONTINUOUS_CURRENT_MA` | `500` / `90` / `38` | Correnti del modello di consumo |
| `TREND_TEMP_STEADY_C_H` / `TREND_TEMP_FAST_C_H` | `0.5` / `2.0` | Soglie delle frecce della temperatura (°C/h) |
| `TREND_PRESS_STEADY_HPA` / `TREND_PRESS_FAST_HPA` | `1.0` / `3.6` | Soglie delle frecce della pressione (hPa/3h) |

**Taratura.** L'ADC dell'ESP32-S3 ha una tolleranza di qualche decina di mV, moltiplicata per 3 dal partitore. Misura la batteria con un multimetro, confrontala con la tensione della pagina 3 e imposta `BATT_CALIBRATION` (per esempio 3,95 / 3,91 = `1.010`).

## Sicurezza

- Non pubblicare mai `secrets.h`: è già escluso da `.gitignore`.
- Imposta sempre una `SECRET_OTA_PASSWORD` robusta: chiunque sulla rete locale potrebbe altrimenti caricare un firmware sul display.
- Il traffico MQTT non è cifrato: usa il display solo su una rete locale fidata.

## Licenza

Distribuito con licenza [MIT](LICENSE).
