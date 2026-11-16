#include <ESP8266WiFi.h>
#include <espnow.h>

uint8_t macESP32[] = {0x68, 0xFE, 0x71, 0x81, 0x8B, 0xA4};   // MAC STA affichee par l'ESP32
const int LED = 2;          // LED bleue integree (allumee a LOW)

#define MARQUEUR    0xFF
#define TAILLE_CMD  3       // montant  (ATmega -> ESP32) : x, y, boutons
#define TAILLE_IMU  2       // descendant (ESP32 -> ATmega) : roulis, tangage
#define IDX_BTN     2

volatile uint8_t imuRecu[TAILLE_IMU];
volatile bool imuNouveau = false;

// Appelee a chaque paquet ESP-NOW recu de l'ESP32
void receptionESP32(uint8_t *mac, uint8_t *donnees, uint8_t taille) {
  if (taille != TAILLE_IMU) return;   // paquet inattendu : ignore
  for (int i = 0; i < TAILLE_IMU; i++) imuRecu[i] = donnees[i]; //donnée pas en RAM
  //elle est stocké en ram mais dans une petite partie qui est écrasé direct après le callback
  imuNouveau = true;
}

void setup() {
  Serial.begin(9600);       // meme vitesse que l'ATmega
  pinMode(LED, OUTPUT);
  digitalWrite(LED, HIGH);  // eteinte au depart

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_set_channel(1);      // meme canal que l'ESP32

  if (esp_now_init() != 0) {
    while (true) {          // erreur : la LED clignote vite
      digitalWrite(LED, !digitalRead(LED));
      delay(100);
    }
  }
  esp_now_set_self_role(ESP_NOW_ROLE_COMBO);                  // envoie ET recoit
  esp_now_add_peer(macESP32, ESP_NOW_ROLE_COMBO, 1, NULL, 0);
  esp_now_register_recv_cb(receptionESP32);
}

void loop() {
  if (Serial.available() >= TAILLE_CMD + 1) {    // au moins 4 octets = une trame complete
    if (Serial.read() == MARQUEUR) {             // sinon l'octet est jete, on reessaie au tour suivant
      uint8_t trame[TAILLE_CMD];
      for (int i = 0; i < TAILLE_CMD; i++) {
        trame[i] = Serial.read();
      }
      esp_now_send(macESP32, trame, TAILLE_CMD);
      digitalWrite(LED, trame[IDX_BTN] ? LOW : HIGH);   // LED allumee si un bouton est appuye
    }
  }


  if (imuNouveau) { //pooling 
    imuNouveau = false;
    Serial.write(MARQUEUR);
    Serial.write(imuRecu[0]);   // roulis
    Serial.write(imuRecu[1]);   // tangage
  }
  /// données en attentes ?
  //execution du callback (receptionESP32)
  
}
