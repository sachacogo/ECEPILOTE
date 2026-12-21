#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include "IMU.h"

EulerAngles angleIMU;
IMU_ST_SENSOR_DATA_FLOAT gyro;
IMU_ST_SENSOR_DATA_FLOAT accel; //le seul qui nous intéresse 
IMU_ST_SENSOR_DATA magn;

float vitesse = 0;      // m/s
float biaisX  = 0;      // valeur de accel.X au repos (mg)
#define SENS_X  1

// ================== Virage au gyroscope (boutons de la telecommande) ==================
#define BIT_BTN1   2    // bit 2 = BTN1 -> 90 deg a droite
#define BIT_BTN2   3    // bit 3 = BTN2 -> 90 deg a gauche
#define BIT_BTN3   4    // bit 4 = BTN3 -> 180 deg (a droite)
#define BIT_SECU   0    // bit 0 = BTN0 -> active / desactive la securite LiDAR
#define SENS_Z    -1    // A REGLER : capGyro doit AUGMENTER quand on tourne le rover a droite (sinon mettre +1)
#define TOLERANCE_VIRAGE  3.0f   // deg : on s'arrete a 3 deg de la cible
#define RALENTI_VIRAGE   30.0f   // deg : en dessous, on ralentit pour limiter le depassement
#define PWM_VIRAGE_MAX    200    // puissance du pivot loin de la cible (0-255)
#define PWM_VIRAGE_MIN    110    // puissance minimale : en dessous, les roues ne glissent plus
#define TIMEOUT_VIRAGE   3000    // ms : securite si le rover est bloque

float biaisGZ = 0;                  // valeur de gyro.Z au repos (deg/s)
volatile float capGyro = 0;         // angle cumule depuis le demarrage (deg), positif vers la droite
volatile bool virageEnCours = false; // vrai pendant un virage : le joystick ne pilote plus les moteurs

volatile float rssiMoy = 0;   // RSSI lisse, en dBm

// ================== Reseau ==================
#include "secrets.h"   // AP_SSID et AP_PASS : copier secrets.example.h en secrets.h
#define CANAL          1     // identique a l'ESP-01S

// MAC STA de l'ESP-01S (A REMPLACER par celle affichee par le mini-programme)
uint8_t macESP01S[] = {0xF0, 0x24, 0xF9, 0xD1, 0x44, 0x98};

// ================== Broches ==================
#define LIDAR_RX      27
#define LED_ALERTE     4    // obstacle proche detecte par le LiDAR
#define LED_CMD        2    // allumee si le bouton ou le SW est appuye
#define I2C_SDA       32   // bus I2C de la carte : OLED
#define I2C_SCL       33

// ================== Ecran OLED ==================
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT  32   // ecran 0,91" du WAVE ROVER : 4 lignes de texte
#define OLED_ADRESSE 0x3C   // essayer 0x3D si l'ecran reste noir
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

#define PERIODE_OLED   100   // ms : ecran a 10 Hz

// ================== Parametres ==================
#define PACKET_LEN     47
#define NB_DEGRES     360
#define TAILLE_TRAME  (8 + NB_DEGRES * 2)
#define PORT_GUI     8888
#define SEUIL_ALERTE  300
#define SEUIL_SORTIE  400
#define INTENSITE_MIN  20
#define SANS_MESURE 65535
#define TIMEOUT_CMD   500   // ms sans message de l'ESP-01S -> commandes au neutre
#define ANGLE_AVANT   270   // direction de l'avant du rover dans le repere du LiDAR (degres)
#define DEMI_CONE      20   // cone surveille : ANGLE_AVANT +/- 20 degres

// Trame recue : [x, y, boutons]
#define TAILLE_CMD  3
#define IDX_X       0   // 0-254, ~127 au centre
#define IDX_Y       1   // 0-254, ~127 au centre
#define IDX_BTN     2   // octet des boutons
#define BIT_BTN     0   // bit 0 = bouton
#define BIT_SW      1   // bit 1 = SW du joystick

HardwareSerial lidarSerial(2);
WiFiUDP udp;

uint8_t bufLidar[PACKET_LEN];
int idx = 0;
uint16_t anglePrecedent = 0;
uint16_t sequence = 0;

uint16_t degreEnCours[NB_DEGRES];   // tour en cours de remplissage (tache LiDAR uniquement)
uint16_t degrePartage[NB_DEGRES];   // dernier tour complet (lu par tacheComm -> GUI)
volatile bool alerte = false;
volatile bool securiteLidar = true;   // false : le LiDAR detecte toujours, mais n'arrete plus le rover

// Commandes : ecrites par le callback ESP-NOW, lues par tacheCmd et tacheI2C
volatile uint8_t recu[TAILLE_CMD] = {127, 127, 0};   // joystick au centre par defaut
volatile uint32_t dernierMessage = 0;                // millis() du dernier paquet valide
volatile bool cmdNouvelle = false;
volatile uint32_t nbCmdRecues = 0;

volatile bool espNowPret = false;    // mis a vrai par tacheComm une fois ESP-NOW pret

portMUX_TYPE verrou    = portMUX_INITIALIZER_UNLOCKED;   // carte LiDAR
portMUX_TYPE verrouCmd = portMUX_INITIALIZER_UNLOCKED;   // commandes ESP-01S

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

void evaluerAlerte() {
  uint16_t minAvant = SANS_MESURE;
  for (int k = -DEMI_CONE; k <= DEMI_CONE; k++) {
    int a = (ANGLE_AVANT + k + 360) % 360;   // gere le passage 359 -> 0
    if (degrePartage[a] < minAvant) minAvant = degrePartage[a];
  }                                          // <- fin du for : minAvant est le minimum de tout le cone

  if (!alerte && minAvant < SEUIL_ALERTE) {
    alerte = true;      // obstacle trop proche : on declenche l'alerte
    if (securiteLidar) arretUrgence();   // arret seulement si la securite est active
  }
  else if (alerte && minAvant > SEUIL_SORTIE) alerte = false;   // obstacle eloigne : fin de l'alerte

  digitalWrite(LED_ALERTE, alerte ? HIGH : LOW);   // LED allumee si alerte
}

void arretUrgence() {
  ledcWrite(25, 0);       // arret
  ledcWrite(26, 0);
}

void traiterTrame() {
  uint16_t startAngle = lsbMsb(bufLidar, 4); // le LIDAR envoie une trame de 47 octets (), 5/6eme octets représentent l'angle de base
  uint16_t endAngle   = lsbMsb(bufLidar, 42); //pareil pour l'angle final mais sur les octets 43/44

  if (startAngle < anglePrecedent) { //fin d'un tour de lidar (quand on repasse à 0, le startAngle -> le premier angle de chaque trame, redevient plus petit que l'angle d'avant)
    portENTER_CRITICAL(&verrou); //on bloque le verrou pour assurer que sur l'autre coeur, on ne touche pas à une partie de code qui doit attendre 
    memcpy(degrePartage, degreEnCours, sizeof(degreEnCours)); //copie dans degrePartage de degreEnCours
    portEXIT_CRITICAL(&verrou); // fin du bloquage

    viderTampon(degreEnCours, NB_DEGRES); //on remet le tampon a SANS_MESURE pour le tour suivant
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

    int d = (int)angle % NB_DEGRES; //on ne garde que la partie entière de chaque angle
    if (dist < degreEnCours[d]) degreEnCours[d] = dist; //si 2 mesures tombent sur le même angle, on ne garde que le plus petit
    //ainsi, on ne rempli généralement que 8 cases par trame en moyenne et pas 12
  }
}

// Contexte pile WiFi : copie des donnees, LED et drapeaux, rien de bloquant.
void reception(const esp_now_recv_info_t *info,
               const uint8_t *donnees, int taille) {
  if (taille != TAILLE_CMD) return;   // paquet inattendu : ignore
  int8_t rssi = info->rx_ctrl->rssi;

  if (nbCmdRecues == 0) rssiMoy = rssi;                 // 1er paquet : on part de la vraie valeur, pas de 0
  else                  rssiMoy = rssiMoy * 0.875f + rssi * 0.125f;   // = (7 x ancien + nouveau) / 8

  uint32_t maintenant = millis();

  // Joystick tourne de 90 deg vers la droite : on remet les axes dans le repere du rover
  //   avant  -> Y < 127   |   droite -> X > 127
  // (si c'est dans le mauvais sens : recu[IDX_X] = yBrut; recu[IDX_Y] = 254 - xBrut;)
  uint8_t xBrut = min(donnees[IDX_X], (uint8_t)254);   // evite 254 - 255 = 255 en uint8_t
  uint8_t yBrut = min(donnees[IDX_Y], (uint8_t)254);

  portENTER_CRITICAL(&verrouCmd);
  recu[IDX_X]   = 254 - yBrut;   // virage
  recu[IDX_Y]   = xBrut;         // avant / arriere
  recu[IDX_BTN] = donnees[IDX_BTN];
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

    // Ajout de l'ESP-01S comme pair ESP-NOW (utile si on lui renvoie des donnees plus tard)
    esp_now_peer_info_t pair = {};
    memcpy(pair.peer_addr, macESP01S, 6); //on copie l'adresse mac de l'esp01s
    pair.channel = CANAL; //canal 1
    pair.ifidx   = WIFI_IF_STA; //on utilise STA pour communiquer avec esp01s
    pair.encrypt = false;//on ne chiffre pas nos données
    if (esp_now_add_peer(&pair) != ESP_OK) {
      Serial.println("Erreur ajout ESP-01S comme pair");
    } else {
      espNowPret = true; //flag pour dire que on a réussi la connexion 
      Serial.println("ESP-NOW pret (reception joystick).");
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

// Convertit la commande joystick en sens + PWM pour les 2 cotes du rover.
// L'alerte LiDAR est prioritaire : on bloque la marche avant, la marche arriere reste possible.
void moteur_move(uint8_t c[3])
{
  int intensite = (int)c[IDX_X] - 127;   // X : virage
  int direction = (int)c[IDX_Y] - 127;   // Y : avant (< 0) / arriere (> 0)
  if (abs(intensite) < 10) intensite = 0;   // zone morte
  if (abs(direction) < 10) direction = 0;

  // Priorite LiDAR : obstacle devant et on veut avancer -> stop. Reculer reste possible.
  if (alerte && securiteLidar && direction < 0) {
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

// Applique les commandes quand elles arrivent, et remet tout au neutre
// si l'ESP-01S ne donne plus de nouvelles pendant TIMEOUT_CMD ms.
// ================== Virage sur place au gyroscope ==================
// Pivot : un cote en avant, l'autre en arriere. sens = +1 -> droite, -1 -> gauche.
void moteursPivot(int sens, int pwm) {
  if (sens > 0) {                                     // droite : roues gauches en avant, droites en arriere
    digitalWrite(21, HIGH); digitalWrite(17, LOW);    // droite : arriere
    digitalWrite(22, LOW);  digitalWrite(23, HIGH);   // gauche : avant
  } else {                                            // gauche : roues droites en avant, gauches en arriere
    digitalWrite(21, LOW);  digitalWrite(17, HIGH);   // droite : avant
    digitalWrite(22, HIGH); digitalWrite(23, LOW);    // gauche : arriere
  }
  ledcWrite(25, pwm);
  ledcWrite(26, pwm);
}

// Tourne de "cible" degres (positif = droite) en suivant capGyro, mis a jour par tacheI2C.
void faireVirage(float cible) {
  int sens = (cible > 0) ? 1 : -1;
  float depart = capGyro;
  uint32_t t0 = millis();
  virageEnCours = true;
  Serial.printf("Virage de %.0f deg\n", cible);

  for (;;) {
    float reste = cible - (capGyro - depart);         // angle qu'il reste a tourner (signe)
    if (sens * reste <= TOLERANCE_VIRAGE) break;      // cible atteinte

    // Securites : liaison perdue, virage trop long, ou conducteur qui reprend la main (Y hors zone morte)
    uint8_t c[TAILLE_CMD];
    lireCommande(c);
    if (!liaisonActive() || millis() - t0 > TIMEOUT_VIRAGE || abs((int)c[IDX_Y] - 127) >= 10) {
      Serial.println("Virage interrompu");
      break;
    }

    // Pleine puissance loin de la cible, puis ralentissement progressif pour limiter le depassement
    float r = fabsf(reste);
    int pwm = (r >= RALENTI_VIRAGE) ? PWM_VIRAGE_MAX
            : PWM_VIRAGE_MIN + (int)((PWM_VIRAGE_MAX - PWM_VIRAGE_MIN) * r / RALENTI_VIRAGE);
    moteursPivot(sens, pwm);
    vTaskDelay(pdMS_TO_TICKS(5));
  }

  arretUrgence();                                     // PWM a 0
  vTaskDelay(pdMS_TO_TICKS(300));                     // le rover finit de glisser avant la mesure
  Serial.printf("Virage fini : cible %.0f deg, reel %.1f deg\n", cible, capGyro - depart);
  virageEnCours = false;
}

// Detecte l'appui sur BTN1, BTN2 ou BTN3 (front montant) et lance le virage correspondant.
void tacheVirage(void *param) {
  Serial.printf("Tache virage sur coeur %d\n", xPortGetCoreID());
  uint8_t boutonsPrec = 0;

  for (;;) {
    uint8_t c[TAILLE_CMD];
    lireCommande(c);
    uint8_t appui = c[IDX_BTN] & ~boutonsPrec;        // bits qui viennent de passer de 0 a 1
    boutonsPrec = c[IDX_BTN];

    float cible = 0;
    if      (appui & (1 << BIT_BTN1)) cible =   90;   // 90 deg a droite
    else if (appui & (1 << BIT_BTN2)) cible =  -90;   // 90 deg a gauche
    else if (appui & (1 << BIT_BTN3)) cible =  180;   // demi-tour

    if (cible != 0 && liaisonActive()) {
      faireVirage(cible);
      lireCommande(c);
      boutonsPrec = c[IDX_BTN];                       // ignore les appuis faits pendant le virage
    }
    vTaskDelay(pdMS_TO_TICKS(20));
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

      // BTN0 (front montant) : active / desactive la securite LiDAR
      uint8_t appui = c[IDX_BTN] & ~precedent[IDX_BTN];
      if (precedent[IDX_BTN] != 0xFF && (appui & (1 << BIT_SECU))) {
        securiteLidar = !securiteLidar;
        Serial.printf("Securite LiDAR : %s\n", securiteLidar ? "ON" : "OFF");
      }

      if (!virageEnCours) moteur_move(c);   // pendant un virage, c'est tacheVirage qui pilote les moteurs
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

  imuInit();

  // Calibration : rover immobile, on mesure la valeur de X au repos pendant 1 s
  Serial.println("Calibration IMU : ne pas bouger le rover...");
  float somme = 0, sommeGZ = 0;
  for (int i = 0; i < 100; i++) {
    imuDataGet(&angleIMU, &gyro, &accel, &magn);
    somme   += accel.X;
    sommeGZ += gyro.Z;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  biaisX  = somme / 100;
  biaisGZ = sommeGZ / 100;
  Serial.printf("Biais X = %.1f mg | biais gyro Z = %.2f deg/s\n", biaisX, biaisGZ);

  bool oledOK = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADRESSE);
  if (!oledOK) {
    Serial.println("OLED introuvable");
  } else {
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
  }

  uint32_t tOled = 0, tIMU = millis();             // tIMU part de maintenant : pas de dt geant au 1er tour

  for (;;) {
    uint32_t maintenant = millis();

    // Lecture IMU + calcul de la vitesse (100 Hz)
    if (maintenant - tIMU >= 10) {
      float dt = (maintenant - tIMU) / 1000.0;     // secondes
      tIMU = maintenant;
      imuDataGet(&angleIMU, &gyro, &accel, &magn);

      float aX = SENS_X * (accel.X - biaisX) * 9.807f / 1000.0f;   // m/s²
      vitesse += aX * dt;

      // Cap : integration de la vitesse de rotation autour de Z (deg/s -> deg)
      capGyro += SENS_Z * (gyro.Z - biaisGZ) * dt;

      // Rover a l'arret (memes conditions que moteur_move) -> on remet la vitesse a 0
      uint8_t c[TAILLE_CMD];
      lireCommande(c);
      int dy = (int)c[IDX_Y] - 127;
      bool arret = !liaisonActive()
                || abs(dy) < 10                    // meme zone morte que moteur_move : Y au centre = moteurs coupes
                || (alerte && securiteLidar && dy < -10);
      if (arret) vitesse = 0;

      // Envoi de la vitesse a la telecommande (10 Hz)
      static uint32_t tEnvoi = 0;
      if (espNowPret && maintenant - tEnvoi >= 100) {
        tEnvoi = maintenant;
        uint8_t trame[3];
        trame[0] = constrain((int)(vitesse * 100) + 127, 0, 254);   // vitesse
        trame[1] = constrain(-(int)lroundf(rssiMoy), 0, 254);      // -58 dBm -> 58
        trame[2] = alerte ? 1 : 0;                                 // drapeaux
        esp_now_send(macESP01S, trame, 3);
      }
    }

    // Ecran (10 Hz)
    if (oledOK && maintenant - tOled >= PERIODE_OLED) {
      tOled = maintenant;

      uint8_t c[TAILLE_CMD];
      lireCommande(c);

      display.clearDisplay();
      display.setTextSize(1);
      display.setCursor(0, 0);
      display.printf("X:%3u  Y:%3u\n", c[IDX_X], c[IDX_Y]);
      display.printf("BTN:%d  SW:%d\n", (c[IDX_BTN] >> BIT_BTN) & 1, (c[IDX_BTN] >> BIT_SW) & 1);
      display.printf("V : %d cm/s\n", (int)(vitesse * 100));
      display.printf("Cap : %d deg%s", (int)capGyro, virageEnCours ? " VIRAGE" : "");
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

  viderTampon(degreEnCours, NB_DEGRES);
  viderTampon(degrePartage, NB_DEGRES);

  // Moteurs initialises AVANT de lancer les taches (la tache LiDAR peut appeler arretUrgence())
  //droite
  pinMode(21, OUTPUT);
  pinMode(17, OUTPUT);
  //gauche
  pinMode(22, OUTPUT);
  pinMode(23, OUTPUT);
  //canaux pwm pour les 2 moteurs (1 moteurs par côté)
  ledcAttach(25, 100000, 8); //droite
  ledcAttach(26, 100000, 8); //gauche

  pinMode(5, OUTPUT);
  digitalWrite(5, HIGH);
  delay(500);
  digitalWrite(5, LOW);

  xTaskCreatePinnedToCore(tacheLidar, "lidar", 4096, NULL, 2, NULL, 1); 
  xTaskCreatePinnedToCore(tacheComm,  "comm",  8192, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(tacheCmd,   "cmd",   4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(tacheI2C,   "i2c",   4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(tacheVirage,"virage",4096, NULL, 1, NULL, 0);   // pilotage de la voiture : coeur 0

  //1 TICK = 1 MS
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}