// Copia questo file come "secrets.h" nella stessa cartella e inserisci i tuoi valori.
// secrets.h e' escluso da git (.gitignore): non verra' mai pubblicato.
#pragma once

#define SECRET_WIFI_SSID     "IL_TUO_WIFI_SSID"
#define SECRET_WIFI_PASS     "LA_TUA_WIFI_PASSWORD"

#define SECRET_MQTT_SERVER   "192.168.1.100"
#define SECRET_MQTT_PORT     1883
#define SECRET_MQTT_USER     "mqtt_user"        // "" se il broker non richiede autenticazione
#define SECRET_MQTT_PASS     "mqtt_password"    // "" se il broker non richiede autenticazione

#define SECRET_OTA_PASSWORD  "CambiaQuestaPasswordOTA!"
