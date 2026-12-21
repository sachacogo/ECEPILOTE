#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <avr/wdt.h>      // watchdog : redemarre l'ATmega si la loop se bloque
//#include <mashalah.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

const int VRx = A0;   // axe X du joystick
const int VRy = A1;   // axe Y du joystick
const int SW  = 2;    // clic du joystick
const int BTN0 = 5;   // bouton
const int BTN1 = 6;   // bouton
const int BTN2 = 7;   // bouton
const int BTN3 = 8;   // bouton
const int BUZZER = 12; // PB4 = broche physique 18 de l'ATmega328P

// LED RGB : A REMPLACER par les broches de ton PCB (numerotation Arduino, ex : PB1 = 9)
const int LED_R = 9;
const int LED_G = 10;
const int LED_B = 11;
#define ANODE_COMMUNE 0   // 0 = cathode commune (HIGH = allume), 1 = anode commune (LOW = allume)

#define MARQUEUR    0xFF
#define TAILLE_IMU  3       // descendant : vitesse, -RSSI, drapeaux
#define TIMEOUT_IMU 500     // ms sans trame -> "pas de donnees"
#define BIP_FREQ    2000    // Hz
#define BIP_DUREE   300     // ms

unsigned long dernierEnvoi = 0;
unsigned long dernierAffichage = 0;
unsigned long dernierIMU = 0;

uint8_t xPosition = 127, yPosition = 127;
uint8_t boutons = 0;  // bit 0 = BTN0, bit 1 = SW, bits 2-4 = BTN1-BTN3
int vitesse = 0;      // en cm/s (negatif = marche arriere)
int rssi = 0;         // en dBm (ex : -58)
int alerte = 0;       // 1 = arret d'urgence LiDAR
int alertePrec = 0;   // pour detecter le debut d'une alerte

bool imuVu = false;
bool oledOK = false;

// Allume la LED RGB (couleurs pures : pas besoin de PWM, donc pas de conflit avec tone())
void ledRGB(bool r, bool g, bool b) {
  digitalWrite(LED_R, (r ^ ANODE_COMMUNE) ? HIGH : LOW);
  digitalWrite(LED_G, (g ^ ANODE_COMMUNE) ? HIGH : LOW);
  digitalWrite(LED_B, (b ^ ANODE_COMMUNE) ? HIGH : LOW);
}

void setup() {
  MCUSR = 0;                      // efface la cause du reset precedent
  wdt_disable();                  // pas de watchdog pendant l'initialisation

  Serial.begin(9600);             // meme vitesse que l'ESP-01S

  pinMode(SW, INPUT_PULLUP);      // pull-up interne : relache = HIGH, appuye = LOW
  pinMode(BTN0, INPUT);
  pinMode(BTN1, INPUT);
  pinMode(BTN2, INPUT);
  pinMode(BTN3, INPUT);
  pinMode(BUZZER, OUTPUT);
  digitalWrite(BUZZER, LOW);
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  ledRGB(false, false, true);     // bleu au demarrage : pas encore connecte

  oledOK = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  #if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);   // anti-blocage I2C (dispo seulement sur les cores AVR recents)
  #endif
  if (oledOK) {
    Wire.setClock(400000);        // I2C rapide : l'ecran bloque moins longtemps la loop
    display.setTextColor(SSD1306_WHITE);
  }

  wdt_enable(WDTO_500MS);         // reset si la loop ne repond plus pendant 500 ms (loop = 42 ms max)
}

void loop() {
  wdt_reset();                    // "je suis vivant" a chaque tour


  while (Serial.available() >= TAILLE_IMU + 1) { // une trame complete : marqueur + 3 octets
    if (Serial.read() != MARQUEUR) continue;     // pas un debut de trame : octet jete
    vitesse = (int)Serial.read() - 127;          // octet (0-254) -> cm/s (-127..+127)
    rssi    = -(int)Serial.read();               // 58 -> -58 dBm
    alerte  = Serial.read() & 0x01;              // bit 0 = alerte LiDAR
    dernierIMU = millis();
    imuVu = true;
  }

  // Buzzer : un bip au DEBUT de chaque alerte (front montant), pas en continu
  bool liaison = imuVu && (millis() - dernierIMU < TIMEOUT_IMU);
  int alerteActive = liaison ? alerte : 0;       // liaison perdue : on ignore une alerte perimee
  if (alerteActive && !alertePrec) {
    tone(BUZZER, BIP_FREQ, BIP_DUREE);           // non bloquant : s'arrete tout seul apres BIP_DUREE
  }
  alertePrec = alerteActive;

  // LED RGB : rouge (alerte) > vert (connecte) > bleu (en attente de connexion)
  if (alerteActive)  ledRGB(true,  false, false);
  else if (liaison)  ledRGB(false, true,  false);
  else               ledRGB(false, false, true);

  if (millis() - dernierEnvoi >= 20) {
    dernierEnvoi = millis();

    xPosition = analogRead(VRx) >> 2;           // 10 bits -> 8 bits
    yPosition = analogRead(VRy) >> 2;
    if (xPosition == MARQUEUR) xPosition = 254; // 255 reserve au marqueur
    if (yPosition == MARQUEUR) yPosition = 254;

    boutons = 0;
    if (digitalRead(BTN0) == HIGH) boutons |= (1 << 0);   // bit 0 = BTN0
    if (digitalRead(SW)   == LOW)  boutons |= (1 << 1);   // bit 1 = SW
    if (digitalRead(BTN1) == HIGH) boutons |= (1 << 2);   // bit 2 = BTN1
    if (digitalRead(BTN2) == HIGH) boutons |= (1 << 3);   // bit 3 = BTN2
    if (digitalRead(BTN3) == HIGH) boutons |= (1 << 4);   // bit 4 = BTN3

    Serial.write(MARQUEUR);    // ordre : marqueur, x, y, boutons
    Serial.write(xPosition);
    Serial.write(yPosition);
    Serial.write(boutons);
  }

  if (oledOK && millis() - dernierAffichage >= 100) {
    dernierAffichage = millis();
    bool imuActif = imuVu && (millis() - dernierIMU < TIMEOUT_IMU);

    display.clearDisplay();

    // Ligne 1 : etat de la reception
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.print(imuActif ? (alerte ? "ALERTE" : "IMU OK") : "IMU --");

    // RSSI en haut a droite
    display.setCursor(86, 0);
    if (imuActif) { display.print(rssi); display.print("dBm"); }
    else          { display.print("--dBm"); }

    // Vitesse en gros caracteres
    display.setTextSize(2);
    display.setCursor(0, 16);
    if (imuActif) {
      display.print(vitesse);
      display.print(" cm/s");
    } else {
      display.print("-- cm/s");   // pas de donnee recente : on n'affiche pas une valeur perimee
    }

    // Joystick sur une ligne
    display.setTextSize(1);
    display.setCursor(0, 40);
    display.print("X:");  display.print(xPosition);
    display.print("  Y:"); display.print(yPosition);

    // Boutons : etiquette + carre plein si appuye, vide sinon
    const char    nom[5] = {'0', '1', '2', '3', 'S'};
    const uint8_t bit[5] = { 0,   2,   3,   4,   1 };   // ordre d'affichage -> bit dans "boutons"
    for (int i = 0; i < 5; i++) {
      int x = i * 24;
      display.setCursor(x, 54);
      display.print(nom[i]);
      if (boutons & (1 << bit[i])) display.fillRect(x + 8, 53, 9, 9, SSD1306_WHITE);
      else                         display.drawRect(x + 8, 53, 9, 9, SSD1306_WHITE);
    }

    display.display();
  }
}