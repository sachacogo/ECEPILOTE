#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

const int VRx = A0;   // axe X du joystick
const int VRy = A1;   // axe Y du joystick
const int SW  = 4;    // clic du joystick
const int BTN = 8;    // bouton

#define MARQUEUR    0xFF
#define TAILLE_IMU  2
#define TIMEOUT_IMU 500     // ms sans angles -> "pas de donnees"

unsigned long dernierEnvoi = 0;
unsigned long dernierAffichage = 0;
unsigned long dernierIMU = 0;

uint8_t xPosition = 127, yPosition = 127;
int roulis = 0, tangage = 0;       // en degres
bool imuVu = false;
bool oledOK = false;

void setup() {
  Serial.begin(9600);             // meme vitesse que l'ESP-01S

  pinMode(SW, INPUT_PULLUP);      // pull-up interne : relache = HIGH, appuye = LOW
  pinMode(BTN, INPUT_PULLUP);

  oledOK = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledOK) {
    Wire.setClock(400000);        // I2C rapide : l'ecran bloque moins longtemps la loop
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
  }
}

void loop() {
  
  while (Serial.available() >= TAILLE_IMU + 1) { //vérfie qu'on a bien traité les octets reçus
    if (Serial.read() != MARQUEUR) continue;   // pas un debut de trame : octet jete
    roulis  = (int)Serial.read() - 127;        // decodage : octet -> degres
    tangage = (int)Serial.read() - 127;
    dernierIMU = millis();
    imuVu = true;
  }

  if (millis() - dernierEnvoi >= 20) {
    dernierEnvoi = millis();

    xPosition = analogRead(VRx) >> 2;           // 10 bits -> 8 bits
    yPosition = analogRead(VRy) >> 2;
    if (xPosition == MARQUEUR) {
      xPosition = 254; // 255 reserve au marqueur
    }
    if (yPosition == MARQUEUR) {
      yPosition = 254;
    } 

    uint8_t boutons = 0;
    if (digitalRead(BTN) == LOW) boutons |= (1 << 0);   // bit 0 = bouton
    if (digitalRead(SW)  == LOW) boutons |= (1 << 1);   // bit 1 = SW

    Serial.write(MARQUEUR);    // ordre : marqueur, x, y, boutons
    Serial.write(xPosition);
    Serial.write(yPosition);
    Serial.write(boutons);
  }

  if (oledOK && millis() - dernierAffichage >= 100) {
    dernierAffichage = millis();
    bool imuActif = imuVu && (millis() - dernierIMU < TIMEOUT_IMU);

    display.clearDisplay();
    display.setCursor(0, 0);

    // Colonne de gauche : valeurs
    display.println(imuActif ? "IMU OK" : "IMU --");
    display.print("R: ");  display.println(roulis);
    display.print("T: ");  display.println(tangage);
    display.println();
    display.print("X: ");  display.println(xPosition);
    display.print("Y: ");  display.println(yPosition);

    // Colonne de droite : niveau a bulle
    display.drawCircle(100, 32, 26, SSD1306_WHITE);
    display.drawFastHLine(96, 32, 9, SSD1306_WHITE);   // croix du centre
    display.drawFastVLine(100, 28, 9, SSD1306_WHITE);
    if (imuActif) {
      int bx = 100 + constrain(roulis,  -45, 45) * 22 / 45;   // +-45 deg -> +-22 pixels
      int by = 32  + constrain(tangage, -45, 45) * 22 / 45;
      display.fillCircle(bx, by, 4, SSD1306_WHITE);
    }

    display.display();
  }
}
