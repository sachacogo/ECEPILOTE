#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

// ================== Reseau ==================
const char* AP_SSID = "ECEPILOT";
const char* AP_PASS = "rover1234";
#define CANAL          1     // identique a l'ESP-01S

// MAC STA de l'ESP-01S (A REMPLACER par celle affichee par le mini-programme)
uint8_t macESP01S[] = {0xF0, 0x24, 0xF9, 0xD1, 0x44, 0x98};

// ================== Broches ==================
#define LIDAR_RX      27
#define LED_ALERTE     4    // obstacle proche detecte par le LiDAR
#define LED_CMD        2    // allumee si le bouton ou le SW est appuye
#define I2C_SDA       32   // bus partage : OLED + MPU6050
#define I2C_SCL       33

// ================== Ecran OLED ==================
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT  32   // ecran 0,91" du WAVE ROVER : 4 lignes de texte
#define OLED_ADRESSE 0x3C   // essayer 0x3D si l'ecran reste noir
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ================== IMU MPU6050 ==================
#define MPU_ADRESSE   0x68
#define PERIODE_IMU     10   // ms : lecture IMU a 100 Hz
#define PERIODE_ENVOI   50   // ms : envoi des angles a 20 Hz
#define PERIODE_OLED   100   // ms : ecran a 10 Hz
#define ALPHA         0.98   // filtre complementaire : part du gyroscope

// ================== Parametres ==================
#define PACKET_LEN     47
#define NB_SECTEURS     8
#define NB_DEGRES     360
#define TAILLE_TRAME  (8 + NB_DEGRES * 2)
#define PORT_GUI     8888
#define SEUIL_ALERTE  400
#define SEUIL_SORTIE  500
#define INTENSITE_MIN  20
#define SANS_MESURE 65535
#define TIMEOUT_CMD   500   // ms sans message de l'ESP-01S -> commandes au neutre

// Trame recue : [x, y, boutons]
#define TAILLE_CMD  3
#define IDX_X       0   // 0-254, ~127 au centre
#define IDX_Y       1   // 0-254, ~127 au centre
#define IDX_BTN     2   // octet des boutons
#define BIT_BTN     0   // bit 0 = bouton
#define BIT_SW      1   // bit 1 = SW du joystick

// Trame envoyee : [roulis, tangage], chaque angle code sur 1 a 253
#define TAILLE_IMU  2

HardwareSerial lidarSerial(2);
WiFiUDP udp;

uint8_t bufLidar[PACKET_LEN];
int idx = 0;
uint16_t anglePrecedent = 0;
uint16_t sequence = 0;

uint16_t secteurEnCours[NB_SECTEURS];
uint16_t degreEnCours[NB_DEGRES];
uint16_t secteurStable[NB_SECTEURS];
uint16_t degrePartage[NB_DEGRES];
volatile bool alerte = false;

// Commandes : ecrites par le callback ESP-NOW, lues par tacheCmd et tacheI2C
volatile uint8_t recu[TAILLE_CMD] = {127, 127, 0};   // joystick au centre par defaut
volatile uint32_t dernierMessage = 0;                // millis() du dernier paquet valide
volatile bool cmdNouvelle = false;
volatile uint32_t nbCmdRecues = 0;

// IMU : utilisees uniquement dans tacheI2C
bool imuOK = false;
float roulis = 0, tangage = 0;       // en degres
float biaisGx = 0, biaisGy = 0;      // derive du gyroscope au repos

volatile bool espNowPret = false;    // mis a vrai par tacheComm une fois ESP-NOW pret

portMUX_TYPE verrou    = portMUX_INITIALIZER_UNLOCKED;   // carte LiDAR
portMUX_TYPE verrouCmd = portMUX_INITIALIZER_UNLOCKED;   // commandes ESP-01S
const int secteursAvant[2] = {6, 5};

uint16_t lsbMsb(uint8_t *b, int i) {
  return (b[i + 1] << 8) | b[i];
}

void viderTampon(uint16_t *tab, int taille) {
  for (int i = 0; i < taille; i++) tab[i] = SANS_MESURE;
}

// Copie coherente des commandes (x, y et boutons du meme paquet)
void lireCommande(uint8_t copie[TAILLE_CMD]) {
  portENTER_CRITICAL(&verrouCmd);
  for (int i = 0; i < TAILLE_CMD; i++) copie[i] = recu[i];
  portEXIT_CRITICAL(&verrouCmd);
}

// Vrai si un paquet valide est arrive depuis moins de TIMEOUT_CMD ms
bool liaisonActive() {
  uint32_t dernier;
  portENTER_CRITICAL(&verrouCmd);
  dernier = dernierMessage;          // lu AVANT millis() pour eviter un faux "perdu"
  portEXIT_CRITICAL(&verrouCmd);
  return (nbCmdRecues > 0) && (millis() - dernier < TIMEOUT_CMD);
}

// Angle en degres -> octet de 1 a 253 (jamais 0xFF, reserve au marqueur)
uint8_t encoderAngle(float angle) {
  int v = (int)roundf(angle);
  if (v < -126) v = -126;
  if (v >  126) v =  126;
  return (uint8_t)(v + 127);
}

bool mpuEcrire(uint8_t registre, uint8_t valeur) {
  Wire.beginTransmission(MPU_ADRESSE);
  Wire.write(registre);
  Wire.write(valeur);
  return Wire.endTransmission() == 0;
}

// Lit les 14 octets a partir du registre 0x3B : accel XYZ, temperature, gyro XYZ
bool mpuLire(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADRESSE);
  Wire.write(0x3B);                                   // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADRESSE, 14) != 14) return false;

  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();

  // Le MPU6050 envoie l'octet de poids FORT en premier (inverse du LiDAR)
  ax = (b[0]  << 8) | b[1];
  ay = (b[2]  << 8) | b[3];
  az = (b[4]  << 8) | b[5];
  // b[6], b[7] : temperature, ignoree
  gx = (b[8]  << 8) | b[9];
  gy = (b[10] << 8) | b[11];
  gz = (b[12] << 8) | b[13];
  return true;
}

// Mesure la derive du gyroscope au repos (le rover ne doit pas bouger)
void calibrerGyro() {
  long sommeX = 0, sommeY = 0;
  int n = 0;
  for (int i = 0; i < 200; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (mpuLire(ax, ay, az, gx, gy, gz)) {
      sommeX += gx;
      sommeY += gy;
      n++;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  if (n > 0) {
    biaisGx = sommeX / (float)n;
    biaisGy = sommeY / (float)n;
  }
}

// Filtre complementaire : gyroscope (precis a court terme) + accelerometre (stable a long terme)
void mettreAJourAngles(float dt, bool initialiser) {
  int16_t ax, ay, az, gx, gy, gz;
  if (!mpuLire(ax, ay, az, gx, gy, gz)) return;

  float roulisAcc  = atan2f(ay, az) * 180.0 / PI;
  float tangageAcc = atan2f(-ax, sqrtf((float)ay * ay + (float)az * az)) * 180.0 / PI;

  if (initialiser) {                   // premier calcul : on part de l'accelerometre
    roulis  = roulisAcc;
    tangage = tangageAcc;
    return;
  }

  float vitesseX = (gx - biaisGx) / 131.0;   // degres/s (gamme +-250 deg/s par defaut)
  float vitesseY = (gy - biaisGy) / 131.0;

  roulis  = ALPHA * (roulis  + vitesseX * dt) + (1 - ALPHA) * roulisAcc;
  tangage = ALPHA * (tangage + vitesseY * dt) + (1 - ALPHA) * tangageAcc;
}

void evaluerAlerte() {
  uint16_t minAvant = SANS_MESURE;
  for (int i = 0; i < 2; i++) {
    uint16_t d = secteurStable[secteursAvant[i]]; //secteurAvant donne les indices des 3 secteurs avant et secteurStable donne la valeur (distance) pour chacun
    if (d < minAvant) minAvant = d; //on prend la valeur la plus faible en distance des 3 secteurs et on l'associe à la variable minAvant
  }
  if (!alerte && minAvant < SEUIL_ALERTE) {
    alerte = true; //si la distance est trop faible et que l'alerte n'est pas encore sonnée alors on sonne
      arretUrgence();
  }     
  else if (alerte && minAvant > SEUIL_SORTIE)  alerte = false; //si l'alerte est sonnée mais que on est plus en seuil de danger alors on stop l'alerte

  digitalWrite(LED_ALERTE, alerte ? HIGH : LOW); //led allumée si allerte est à 1
    // DEBUG : a retirer une fois les secteurs regles
  static uint8_t nbTours = 0;
  if (++nbTours >= 5) {                 // 1 tour sur 5 : 2 affichages par seconde
    nbTours = 0;
    Serial.print("Secteurs (mm) :");
    for (int i = 0; i < NB_SECTEURS; i++) Serial.printf(" %d:%u", i, secteurStable[i]);
    Serial.printf(" | min avant = %u | alerte = %d\n", minAvant, alerte);
  }
}
void arretUrgence(){
  ledcWrite(25, 0);       // arret
  ledcWrite(26, 0);
}


void traiterTrame() {
  uint16_t startAngle = lsbMsb(bufLidar, 4); // le LIDAR envoie une trame de 47 octets (), 5/6eme octets représentent l'angle de base
  uint16_t endAngle   = lsbMsb(bufLidar, 42); //pareil pour l'angle final mais sur les octets 43/44

  if (startAngle < anglePrecedent) { //fin d'un tour de lidar (quand on repasse à 0, le startAngle -> le premier angle de chaque trame, redevient plus petit que l'angle d'avant)
    memcpy(secteurStable, secteurEnCours, sizeof(secteurEnCours));//on copie le content de secteurEnCours vers SecteurStable

    portENTER_CRITICAL(&verrou); //on bloque le verrou pour assurer que sur l'autre coeur, on ne touche pas à une partie de code qui doit attendre 
    memcpy(degrePartage, degreEnCours, sizeof(degreEnCours)); //copie dans degrePartage de degreEnCours
    portEXIT_CRITICAL(&verrou); // fin du bloquage

    viderTampon(secteurEnCours, NB_SECTEURS); //on remet que des 1 dans les tampons 
    viderTampon(degreEnCours, NB_DEGRES);
    evaluerAlerte(); //led ou pas led
  }
  anglePrecedent = startAngle; //on associe chaque angle à l'angle d'avant pour ensuite savoir quand est-ce qu'on a fait un tour complet

 //calcul de la largeur total en angle de notre trame
  uint16_t span = (startAngle <= endAngle) //si startAngle est plus petit que endAngle 
                  ? (endAngle - startAngle) //on soustrait les deux pour avoir la l'écart d'angle 
                  : (36000 + endAngle - startAngle); //si jamais on a fait un retour à 0, on ajoute un tour complet  à endAngle pour avoir une valeur positive d'écart d'angle
  uint16_t step = span / 11; //tout ça juste pour connaitre l'angle de chaque mesure : chaque mesure est donc sur x angle 

  /*
  exemple : 
  startAngle : 230°
  endAngle : 239°
  span : 9°
  step : 9/11° pour obtenir le nombre de ° entre 2 cases de notre tableau
  */

  for (int i = 0; i < 12; i++) {
    //sur les 12 mesures, elles sont composés de 3 octets : 2 octets de distance et 1 d'intensité ( de 6 à 41)
    uint16_t dist  = lsbMsb(bufLidar, 6 + i * 3); //on prend les 2 premiers octets de chaque mesure dans la variable dist
    uint8_t  inten = bufLidar[8 + i * 3]; //on prend le 3eme octets de chaque mesure dans la variable inten
    if (dist == 0 || inten < INTENSITE_MIN) continue; //si une mesure est problématique : on skip et on passe au i suivant

    float angle = ((startAngle + step * i) % 36000) / 100.0; //on associe chaque step à un angle 

    int s = (int)(angle / (360.0 / NB_SECTEURS)) % NB_SECTEURS; //dans quel secteur tombe chaque mesure (rappel les secteur c'est 45°) (on regarde la partie entière et c'est le secteur)
    if (dist < secteurEnCours[s]) secteurEnCours[s] = dist; //on ne garde que la valeur la plus proche de chaque secteur (utile par exemple pour l'alarme)

    int d = (int)angle % NB_DEGRES; //on ne garde que la partie entière de chaque angle
    if (dist < degreEnCours[d]) degreEnCours[d] = dist; //si 2 mesures tombent sur le même angle, on ne garde que le plus petit
    //ainsi, on ne rempli généralement que 8 cases par trame en moyenne et pas 12
  }
}

// Contexte pile WiFi : copie des donnees, LED et drapeaux, rien de bloquant.
void reception(const esp_now_recv_info_t *info,
               const uint8_t *donnees, int taille) {
  if (taille != TAILLE_CMD) return;   // paquet inattendu : ignore

  uint32_t maintenant = millis();

  portENTER_CRITICAL(&verrouCmd);
  for (int i = 0; i < TAILLE_CMD; i++) recu[i] = donnees[i];
  dernierMessage = maintenant;
  portEXIT_CRITICAL(&verrouCmd);

  digitalWrite(LED_CMD, donnees[IDX_BTN] ? HIGH : LOW);   // allumee si bouton ou SW appuye
  cmdNouvelle = true;
  nbCmdRecues++;
}

void tacheLidar(void *param) {
  lidarSerial.setRxBufferSize(2048); // 2048 octets de stockage 
  lidarSerial.begin(230400, SERIAL_8N1, LIDAR_RX, -1); //230400 bit/s - 10bit -> 1 start 1 stop 8 données - RX
  Serial.printf("Tache LiDAR sur coeur %d\n", xPortGetCoreID()); 

  for (;;) { //loop de notre tache
    while (lidarSerial.available()) {//lire tous les octets en attente
      uint8_t c = lidarSerial.read();
      if (idx == 0 && c != 0x54) continue; //permet de avoir le bon début de notre trame
      if (idx == 1 && c != 0x2C) { idx = 0; continue; }
      bufLidar[idx++] = c;

      if (idx == PACKET_LEN) { //vérifie que on a bien lu toutes les octets de notre trame
        idx = 0;
        traiterTrame();
      }
    }
    vTaskDelay(1);
  }
}

void tacheComm(void *param) {
  Serial.printf("Tache comm sur coeur %d\n", xPortGetCoreID()); //on récupère le coeur utilisé pour cette tache

  // Mode mixte : AP pour le laptop, STA conservee pour ESP-NOW
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS, CANAL); //on a qu'une radio et donc on met la connection esp32-PC et esp32-esp01s sur le meme canal
  esp_wifi_set_channel(CANAL, WIFI_SECOND_CHAN_NONE); //on reprécise le canal et pas de canal secondaire
  WiFi.setSleep(false); //pas de mise en veille 

  Serial.println();
  Serial.printf("Point d'acces \"%s\" sur canal %d\n", AP_SSID, CANAL);
  Serial.print("IP (pour le GUI) : ");
  Serial.println(WiFi.softAPIP()); //adresse IP esp32
  Serial.print("MAC STA (cible ESP-NOW) : ");
  Serial.println(WiFi.macAddress()); //adresse MAC esp32

  if (esp_now_init() != ESP_OK) { //check que la connextion se fait
    Serial.println("Erreur init ESP-NOW");
  } else {
    esp_now_register_recv_cb(reception);//on dit que reception sera notre callback

    // Ajout de l'ESP-01S comme destinataire (pour lui envoyer les angles)
    esp_now_peer_info_t pair = {};
    memcpy(pair.peer_addr, macESP01S, 6); //on copie l'adresse mac de l'esp01s
    pair.channel = CANAL; //canal 1
    pair.ifidx   = WIFI_IF_STA; //on utilise STA pour communiquer avec esp01s
    pair.encrypt = false;//on ne chiffre pas nos données
    if (esp_now_add_peer(&pair) != ESP_OK) {
      Serial.println("Erreur ajout ESP-01S comme pair");
    } else {
      espNowPret = true; //flag pour dire que on a réussi la connexion 
      Serial.println("ESP-NOW pret (reception joystick + envoi IMU).");
    }
  }

  IPAddress diffusion(192, 168, 4, 255); //adresse de diffusion du réseau ecepilot
  udp.begin(PORT_GUI); //on ouvre un port UDP pour la com wifi

  uint8_t trame[TAILLE_TRAME];  //tableau qu'on va envoyé au pc par UDP (plus grand que celui en dessous car il y'a des paramètres en plus (comme la MARQUE))
  uint16_t copie[NB_DEGRES]; //tableau qui va copier le tableau angle/distance qu'on a rempli

  for (;;) {//loop de la task
    portENTER_CRITICAL(&verrou); //on vérouille 
    memcpy(copie, degrePartage, sizeof(copie)); //on copie les données du tableau avec une distance associé à chaque degré 
    portEXIT_CRITICAL(&verrou);//on relache

    trame[0] = 'L'; trame[1] = 'D'; trame[2] = 'A'; trame[3] = 'R'; //signature 
    trame[4] = alerte ? 0x01 : 0x00; //est-ce que on est trop proche d'un mur ! ???
    trame[5] = 0; //on utilise pas
    trame[6] = sequence & 0xFF; //8 premiers bits de sequences
    trame[7] = sequence >> 8; // 8 derniers bits de séquence

    for (int i = 0; i < NB_DEGRES; i++) { //on rempli toutes la partie donnée avec le tableau copie
      trame[8 + i * 2]     = copie[i] & 0xFF;
      trame[8 + i * 2 + 1] = copie[i] >> 8;
    }

    udp.beginPacket(diffusion, PORT_GUI);
    udp.write(trame, TAILLE_TRAME);
    udp.endPacket();

    if (sequence % 20 == 0) {
      Serial.printf("Trame #%u | paquets ESP-01S recus : %u\n", sequence, nbCmdRecues);
    }
    sequence++;

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// Affiche les commandes quand elles changent, et remet tout au neutre
// si l'ESP-01S ne donne plus de nouvelles pendant TIMEOUT_CMD ms.
void moteur_move(uint8_t c[3])
{
  int intensite = (int)c[IDX_X] - 127;   // X : virage
  int direction = (int)c[IDX_Y] - 127;   // Y : avant (< 0) / arriere (> 0)
  if (abs(intensite) < 10) intensite = 0;   // zone morte
  if (abs(direction) < 10) direction = 0;

  // Priorite LiDAR : obstacle devant et on veut avancer -> stop. Reculer reste possible.
  if (alerte && direction < 0) {
    arretUrgence();
    return;
  }

  if (direction < 0) {                      // marche avant
    int v = -2*direction;                     // vitesse positive
    digitalWrite(21, LOW);  digitalWrite(17, HIGH);
    digitalWrite(22, LOW);  digitalWrite(23, HIGH);
    ledcWrite(25, constrain(v - intensite, 0, 255));
    ledcWrite(26, constrain(v + intensite, 0, 255));

  } else if (direction > 0) {               // marche arriere
    int v = 2*direction;
    digitalWrite(21, HIGH); digitalWrite(17, LOW);
    digitalWrite(22, HIGH); digitalWrite(23, LOW);
    ledcWrite(25, constrain(v - intensite, 0, 255));
    ledcWrite(26, constrain(v + intensite, 0, 255));

  } else {                                  // arret
    ledcWrite(25, 0);
    ledcWrite(26, 0);
  }



}

void tacheCmd(void *param) {
  Serial.printf("Tache CMD sur coeur %d\n", xPortGetCoreID());

  uint8_t precedent[TAILLE_CMD] = {0, 0, 0xFF};   // valeurs impossibles : force le 1er affichage
  bool liaisonOK = false;

  for (;;) {
    bool actif = liaisonActive();

    // Perte de liaison : retour au neutre (joystick au centre, boutons relaches)
    if (liaisonOK && !actif) {
      liaisonOK = false;
      portENTER_CRITICAL(&verrouCmd);
      recu[IDX_X]   = 127;
      recu[IDX_Y]   = 127;
      recu[IDX_BTN] = 0;
      portEXIT_CRITICAL(&verrouCmd);
       arretUrgence();   // plus de paquets -> PWM a 0
      digitalWrite(LED_CMD, LOW);
      Serial.println("Liaison ESP-01S perdue : commandes au neutre");
    }

    if (cmdNouvelle) {
      cmdNouvelle = false;
      if (!liaisonOK) {
        liaisonOK = true;
        Serial.println("Liaison ESP-01S etablie");
      }

      uint8_t c[TAILLE_CMD];
      lireCommande(c);
      moteur_move(c);
      if (c[IDX_X] != precedent[IDX_X] || c[IDX_Y] != precedent[IDX_Y] || c[IDX_BTN] != precedent[IDX_BTN]) {
        Serial.printf("X=%3u Y=%3u | BTN=%d SW=%d\n",
                      c[IDX_X], c[IDX_Y],
                      (c[IDX_BTN] >> BIT_BTN) & 1,
                      (c[IDX_BTN] >> BIT_SW)  & 1);
        for (int i = 0; i < TAILLE_CMD; i++) precedent[i] = c[i];
      }
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void tacheI2C(void *param) {
  Serial.printf("Tache I2C sur coeur %d\n", xPortGetCoreID());

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);                           // I2C rapide

  bool oledOK = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADRESSE);
  if (!oledOK) {
    Serial.println("OLED introuvable");
  } else {
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
  }

  imuOK = mpuEcrire(0x6B, 0x00);                   // PWR_MGMT_1 = 0 : reveille le MPU6050
  if (imuOK) {
    Serial.println("MPU6050 detecte, calibration : ne pas bouger le rover...");
    calibrerGyro();
    mettreAJourAngles(0, true);
    Serial.println("Calibration terminee.");
  } else {
    Serial.println("MPU6050 introuvable");
  }

  uint32_t tIMU = millis(), tEnvoi = 0, tOled = 0;

  for (;;) {
    uint32_t maintenant = millis();

    // 1. Lecture IMU (100 Hz)
    if (imuOK && maintenant - tIMU >= PERIODE_IMU) {
      float dt = (maintenant - tIMU) / 1000.0;     // temps reel ecoule, en secondes
      tIMU = maintenant;
      mettreAJourAngles(dt, false);
    }

    // 2. Envoi des angles a l'ESP-01S (20 Hz)
    if (imuOK && espNowPret && maintenant - tEnvoi >= PERIODE_ENVOI) {
      tEnvoi = maintenant;
      uint8_t paquet[TAILLE_IMU];
      paquet[0] = encoderAngle(roulis);
      paquet[1] = encoderAngle(tangage);
      esp_now_send(macESP01S, paquet, TAILLE_IMU);
    }

    // 3. Ecran (10 Hz) : X, Y et boutons recus
    if (oledOK && maintenant - tOled >= PERIODE_OLED) {
      tOled = maintenant;

      uint8_t c[TAILLE_CMD];
      lireCommande(c);

      display.clearDisplay();
      display.setTextSize(1);
      display.setCursor(0, 0);
      display.printf("X   : %3u\n", c[IDX_X]);
      display.printf("Y   : %3u\n", c[IDX_Y]);
      display.printf("BTN : %d\n", (c[IDX_BTN] >> BIT_BTN) & 1);
      display.printf("SW  : %d\n", (c[IDX_BTN] >> BIT_SW)  & 1);
      display.display();
    }

    vTaskDelay(1);
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(LED_ALERTE, OUTPUT);
  pinMode(LED_CMD, OUTPUT);
  digitalWrite(LED_ALERTE, LOW);
  digitalWrite(LED_CMD, LOW);

  viderTampon(secteurEnCours, NB_SECTEURS);
  viderTampon(secteurStable, NB_SECTEURS);
  viderTampon(degreEnCours, NB_DEGRES);
  viderTampon(degrePartage, NB_DEGRES);

  xTaskCreatePinnedToCore(tacheLidar, "lidar", 4096, NULL, 2, NULL, 0); 
  xTaskCreatePinnedToCore(tacheComm,  "comm",  8192, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(tacheCmd,   "cmd",   4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(tacheI2C,   "i2c",   4096, NULL, 1, NULL, 0);

//droite
  pinMode(21, OUTPUT);
  pinMode(17, OUTPUT);
//gauche
  pinMode(22, OUTPUT);
  pinMode(23, OUTPUT);

//canaux pwm pour les 2 moteurs (1 moteurs par côté)
  ledcAttach(25, 100000, 8); //droite
  ledcAttach(26, 100000, 8); //gauche 


  //1 TICK = 1 MS
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
