// ===== DEBUG MANETTE (ATmega) =====
// Lit le bouton et le SW, envoie les trames a l'ESP-01S (meme format que le vrai code :
// marqueur, x, y, boutons) et affiche sur l'OLED :
//  - l'etat brut des boutons
//  - l'octet envoye
//  - ce que l'ESP-01S dit avoir recu (il renvoie un echo)

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

const int VRx = A0;   // axe X du joystick
const int VRy = A1;   // axe Y du joystick
// Numeros Arduino (PDx = x, PBx = 8 + x), PAS les numeros de broche de la puce
const int SW  = PIN_PD7;    // Bouton1 (PD5, broche 11 de la puce)
const int BTN = PIN_PB0;    // Bouton2 (PD6, broche 12 de la puce)

// Bouton cable vers le 5V + resistance de tirage vers le GND : appuye = HIGH
// (si un jour le bouton est cable vers le GND : mettre LOW et INPUT_PULLUP)
#define APPUYE       HIGH

#define MARQUEUR     0xFF
#define TAILLE_ECHO  2      // echo de l'ESP-01S : boutons recus, compteur
#define TIMEOUT_ESP  500    // ms sans echo -> "pas de reponse"

unsigned long dernierEnvoi = 0;
unsigned long dernierAffichage = 0;
unsigned long dernierEcho = 0;
unsigned long nbEnvoyes = 0;
unsigned long nbEchos = 0;

uint8_t xPosition = 127, yPosition = 127;
uint8_t boutons = 0;          // octet envoye
uint8_t espBoutons = 0;       // octet que l'ESP-01S dit avoir recu
bool echoVu = false;
bool oledOK = false;

// Affiche un octet en binaire sur 8 chiffres (bit 7 a gauche, bit 0 a droite)
void afficherBinaire(uint8_t v) {
  for (int i = 7; i >= 0; i--) display.print((v >> i) & 1);
}

void setup() {
  Serial.begin(9600);             // meme vitesse que l'ESP-01S

  pinMode(SW, INPUT);             // pas de pull-up interne : la resistance externe tire vers le GND
  pinMode(BTN, INPUT_PULLUP);

  oledOK = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledOK) {
    Wire.setClock(400000);
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
  }
}

void loop() {
  // 1. Lecture des echos de l'ESP-01S : [MARQUEUR, boutons recus, compteur]
  while (Serial.available() >= TAILLE_ECHO + 1) {
    if (Serial.read() != MARQUEUR) continue;   // pas un debut de trame : octet jete
    espBoutons = Serial.read();
    Serial.read();                             // compteur, pas utilise ici
    dernierEcho = millis();
    echoVu = true;
    nbEchos++;
  }

  // 2. Lecture des boutons et envoi a 50 Hz (identique au vrai code)
  if (millis() - dernierEnvoi >= 20) {
    dernierEnvoi = millis();

    xPosition = analogRead(VRx) >> 2;
    yPosition = analogRead(VRy) >> 2;
    if (xPosition == MARQUEUR) xPosition = 254;
    if (yPosition == MARQUEUR) yPosition = 254;

    boutons = 0;
    if (digitalRead(BTN) == APPUYE) boutons |= (1 << 0);   // bit 0 = bouton
    if (digitalRead(SW)  == APPUYE) boutons |= (1 << 1);   // bit 1 = SW

    Serial.write(MARQUEUR);
    Serial.write(xPosition);
    Serial.write(yPosition);
    Serial.write(boutons);
    nbEnvoyes++;
  }

  // 3. Ecran a 10 Hz
  if (oledOK && millis() - dernierAffichage >= 100) {
    dernierAffichage = millis();
    bool espOK = echoVu && (millis() - dernierEcho < TIMEOUT_ESP);

    display.clearDisplay();
    display.setCursor(0, 0);

    display.println("== DEBUG MANETTE ==");

    display.print("BTN D");  display.print(BTN);  display.print(": ");
    display.println(digitalRead(BTN) == APPUYE ? "APPUYE" : "relache");
    display.print("SW  D");  display.print(SW);   display.print(": ");
    display.println(digitalRead(SW) == APPUYE ? "APPUYE" : "relache");

    display.print("Envoye: ");
    afficherBinaire(boutons);
    display.println();

    display.print("X:");   display.print(xPosition);
    display.print(" Y:");  display.println(yPosition);

    display.print("Trames env: ");
    display.println(nbEnvoyes);

    if (espOK) {
      display.print("ESP:    ");
      afficherBinaire(espBoutons);
      display.println(espBoutons == boutons ? " OK" : " !=");
    } else {
      display.println("ESP: PAS DE REPONSE");
    }

    display.print("Echos recus: ");
    display.println(nbEchos);

    display.display();
  }
}
