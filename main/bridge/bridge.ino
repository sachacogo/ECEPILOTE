#include <ESP8266WiFi.h>
#include <espnow.h>

uint8_t macESP32[] = {0x30, 0x76, 0xF5, 0x7C, 0x36, 0xB8};   // MAC STA affichee par l'ESP32
const int LED = 2;          // LED bleue integree (allumee a LOW)

#define MARQUEUR    0xFF
#define TAILLE_CMD  3       // montant  (ATmega -> ESP32) : x, y, boutons
#define TAILLE_IMU  3       // descendant (ESP32 -> ATmega) : roulis, tangage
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

// ===== Mesure memoire (ESP8266) =====
#define RAM_TOTALE_ESP8266 81920UL   // 80 Ko de RAM de donnees (DRAM) pour le programme

void afficherMemoire() {
  uint32_t flash    = ESP.getSketchSize();
  uint32_t flashMax = flash + ESP.getFreeSketchSpace();
  uint32_t libre    = ESP.getFreeHeap();
  uint32_t utilisee = RAM_TOTALE_ESP8266 - libre;   // estimation : inclut la pile Wi-Fi

  Serial.println();
  Serial.println(F("=== MEMOIRE ESP-01S (ESP8266) ==="));
  Serial.printf("Flash programme : %u / %u octets (%u %%)\n", flash, flashMax, 100 * flash / flashMax);
  Serial.printf("RAM utilisee    : %u / %u octets (%u %%)\n", utilisee, RAM_TOTALE_ESP8266, 100 * utilisee / RAM_TOTALE_ESP8266);
  Serial.printf("Tas libre       : %u octets (fragmentation %u %%)\n", libre, ESP.getHeapFragmentation());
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

  afficherMemoire();
}

void loop() {
  if (Serial.available() >= TAILLE_CMD + 1) {    // au moins 4 octets = une trame complete
    if (Serial.read() == MARQUEUR) {             // sinon l'octet est jete, on reessaie au tour suivant
      uint8_t trame[TAILLE_CMD]; //init un tableau de 3 octets
      for (int i = 0; i < TAILLE_CMD; i++) {
        trame[i] = Serial.read(); //on rempli la trame de JoyX JoyY Bouton
      }
      esp_now_send(macESP32, trame, TAILLE_CMD);
      digitalWrite(LED, trame[IDX_BTN] ? LOW : HIGH);   // LED allumee si un bouton est appuye
    }
  }


  if (imuNouveau) { //polling 
    imuNouveau = false;
    Serial.write(MARQUEUR);
    Serial.write(imuRecu[0]);   
    Serial.write(imuRecu[1]);   
    Serial.write(imuRecu[2]);   

  }
  /// données en attentes ?
  //execution du callback (receptionESP32)
  
}
