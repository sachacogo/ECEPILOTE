// ===== DEBUG ESP-01S : JOYSTICK =====
// Recoit les trames de l'ATmega (marqueur, x, y, boutons).
// LED (GPIO2 / IO2) :
//   petit flash toutes les secondes -> programme OK mais aucune trame recue
//   allumee                         -> X > 200 ou Y > 200
//   eteinte                         -> joystick en dessous de 200 sur les deux axes
// Renvoie aussi l'echo des boutons, pour que l'OLED de l'ATmega continue d'afficher "ESP: OK".

#include <ESP8266WiFi.h>

const int LED = 2;          // LED bleue integree + LED externe sur IO2 (allumees a LOW)

#define MARQUEUR    0xFF
#define TAILLE_CMD  3       // x, y, boutons
#define IDX_X       0
#define IDX_Y       1
#define IDX_BTN     2
#define SEUIL       200
#define TIMEOUT     500     // ms sans trame -> mode "en attente"

uint8_t x = 127, y = 127;
uint8_t compteur = 0;
unsigned long derniereTrame = 0;
bool trameVue = false;

void setup() {
  Serial.begin(9600);       // meme vitesse que l'ATmega
  WiFi.mode(WIFI_OFF);      // radio coupee pendant le test

  pinMode(LED, OUTPUT);
  digitalWrite(LED, HIGH);  // eteinte au depart
}

void loop() {
  // 1. Reception des trames de l'ATmega
  while (Serial.available() >= TAILLE_CMD + 1) {
    if (Serial.read() != MARQUEUR) continue;   // pas un debut de trame : octet jete

    uint8_t trame[TAILLE_CMD];
    for (int i = 0; i < TAILLE_CMD; i++) trame[i] = Serial.read();

    x = trame[IDX_X];
    y = trame[IDX_Y];
    compteur = (compteur + 1) % 250;           // jamais 0xFF (reserve au marqueur)
    derniereTrame = millis();
    trameVue = true;

    // Echo vers l'ATmega : [MARQUEUR, boutons recus, compteur]
    uint8_t boutons = trame[IDX_BTN];
    Serial.write(MARQUEUR);
    Serial.write(boutons == MARQUEUR ? 0xFE : boutons);
    Serial.write(compteur);
  }

  // 2. Etat de la LED
  unsigned long t = millis();
  bool allumee;

  if (!trameVue || t - derniereTrame > TIMEOUT) {
    allumee = (t % 1000) < 50;                 // en attente : petit flash chaque seconde
  } else {
    allumee = (x > SEUIL) || (y > SEUIL);      // au moins un axe au-dessus de 200
  }

  digitalWrite(LED, allumee ? LOW : HIGH);
}