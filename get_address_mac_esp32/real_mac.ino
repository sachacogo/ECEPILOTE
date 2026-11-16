#include <WiFi.h>
#include <esp_wifi.h>

uint8_t mac[6];

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  WiFi.STA.begin();
  esp_wifi_get_mac(WIFI_IF_STA, mac);
}

void loop() {
  Serial.print("Adresse MAC : ");
  Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  Serial.print("A copier dans l'ESP-01S : uint8_t macESP32[] = {");
  Serial.printf("0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X};\n\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  delay(3000);
}