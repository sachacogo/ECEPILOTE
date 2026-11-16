#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const int PIN_LED = 4;

void reception(const esp_now_recv_info_t *info, const uint8_t *donnees, int taille) {
  digitalWrite(PIN_LED, donnees[0]);

  Serial.print("Signal : ");
  Serial.print(info->rx_ctrl->rssi);   // puissance du signal reçu
  Serial.println(" dBm");
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);

  esp_now_init();
  esp_now_register_recv_cb(reception);
}

void loop() {
}