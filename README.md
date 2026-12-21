# ECE Pilote

Rover télécommandé par une manette sur **PCB maison**, avec liaison radio **ESP-NOW**,
**arrêt d'urgence par LiDAR 360°** et **virages automatiques au gyroscope**.

## Mon rôle

**J'ai développé l'ensemble du logiciel embarqué du projet**, sur trois microcontrôleurs qui
communiquent entre eux :

- **Manette (ATmega328P)** : joystick et boutons, écran OLED, buzzer, LED RGB, watchdog, et le
  protocole de trames vers le pont radio.
- **Pont radio (ESP-01S)** : passerelle UART ↔ ESP-NOW dans les deux sens.
- **Rover (ESP32, FreeRTOS)** : commande des moteurs, lecture du LiDAR et arrêt d'urgence, estimation
  de la vitesse et virages précis grâce à l'IMU, liaison Wi-Fi vers le PC. Cinq tâches réparties
  sur les deux cœurs.

**Résultats mesurés** : arrêt à 27,5 cm d'un obstacle sans le toucher · distance LiDAR juste à 2 mm
près · vitesse à 3 % près · virages à moins de 2,5° de la cible.

**Compétences** : C/C++ embarqué · ATmega328P · ESP32 et FreeRTOS · ESP-NOW, UART, I²C, UDP ·
LiDAR · IMU · tests à l'oscilloscope

Projet technique ING4 Systèmes embarqués, ECE Paris, 2026, en équipe de trois.
Rapport complet (61 pages, en anglais) : [`docs/rapport_projet.pdf`](docs/rapport_projet.pdf).

<!-- Photo de la manette et du rover à ajouter ici, par exemple : ![ECE Pilote](docs/rover.jpg) -->

## Architecture

```
 MANETTE (PCB maison)                                  ROVER (Waveshare WAVE ROVER, ESP32)
 ┌──────────────────────┐   UART    ┌──────────┐ ESP-NOW ┌──────────────────────────────────┐
 │ ATmega328P           │  9600 Bd  │ ESP-01S  │ ──────> │ ESP32 · FreeRTOS, 5 tâches       │
 │ joystick, 4 boutons  │ ────────> │ (pont    │         │ moteurs, LiDAR 360°, IMU, OLED   │
 │ OLED 128×64, buzzer, │ <──────── │  radio)  │ <────── │                                  │
 │ LED RGB, watchdog    │           └──────────┘ retour  └───────────────┬──────────────────┘
 └──────────────────────┘                                                │ Wi-Fi (point d'accès)
                                                                         │ UDP, port 8888
                                                                 ┌───────▼────────┐
                                                                 │ PC : vue LiDAR │
                                                                 └────────────────┘
```

- **Aller** (toutes les 20 ms) : position du joystick et état des boutons, en trames de 4 octets
  `0xFF, x, y, boutons`.
- **Retour** : vitesse du rover, force du signal (RSSI) et alerte d'obstacle, affichés sur l'écran de
  la manette. La LED passe au vert quand la liaison est active, au rouge en cas d'obstacle, et le
  buzzer bipe au début de chaque alerte.

## Fonctionnalités

**Manette**
- PCB conçu par l'équipe autour d'un ATmega328P (schéma et routage sous KiCad, soudure), avec
  joystick, quatre boutons, écran OLED, buzzer et LED RGB. L'ATmega est programmé directement en
  ISP.
- Bonus : un volant imprimé en 3D autour de la manette.
- Watchdog de 500 ms : la manette redémarre seule si le programme se bloque.
- Une valeur périmée n'est jamais affichée : sans trame depuis 500 ms, l'écran indique `--`.

**Rover**
- **Arrêt d'urgence LiDAR** : un cône de ±20° devant le rover est surveillé à chaque tour. Sous
  30 cm, la marche avant est bloquée mais la marche arrière reste possible. Un seuil de sortie à
  40 cm évite les oscillations. Un bouton désactive cette sécurité.
- **Virages précis au gyroscope** : 90° à droite, 90° à gauche ou demi-tour d'un appui. Le rover
  ralentit près de la cible pour limiter le dépassement, et le virage s'interrompt si la liaison est
  perdue ou si le conducteur reprend la main.
- **Sécurité de liaison** : sans commande depuis 500 ms, les moteurs reviennent au neutre.
- **Estimation de la vitesse** par intégration de l'accéléromètre, avec correction du biais au repos.
- **Multitâche FreeRTOS** sur les deux cœurs de l'ESP32 : lecture du LiDAR seule sur un cœur ;
  communication, commandes, capteurs et virages sur l'autre. Les données partagées sont protégées par
  des sections critiques.
- Une seule radio pour deux liaisons : le point d'accès Wi-Fi du PC et ESP-NOW partagent le canal 1.

**Vue LiDAR sur PC** (`gui_lidar.py`)
- Radar en temps réel, avec le cône de sécurité, l'alerte et cinq échelles de 1 à 12 m.

## Résultats des tests

Chaque exigence a été vérifiée avec un protocole et un critère chiffré (détail dans le rapport).

| Test | Résultat |
|---|---|
| Arrêt d'urgence LiDAR (seuil 30 cm) | Arrêt à 27,5 cm, sans toucher l'obstacle ; la marche arrière reste possible |
| Distance LiDAR contre mètre ruban | Écart de 2 mm au plus (critère : 10 mm) |
| Vitesse estimée par l'IMU | À 3 % de la vitesse réelle |
| Virages automatiques au gyroscope | Erreur de 1,5° (90° droite), 2,4° (90° gauche), 1,2° (demi-tour) |
| Liaison UART manette (oscilloscope) | 9 600 bit/s, une trame toutes les 20 ms, trames décodées correctement |
| Écran OLED | I²C à 400 kHz, rafraîchi toutes les 100 ms |
| Répartition sur les cœurs de l'ESP32 | LiDAR seul sur le cœur 1, pilotage et Wi-Fi sur le cœur 0 |

## Contenu du dépôt

| Dossier | Rôle |
|---|---|
| `main/control/` | Programme de la manette (ATmega328P) |
| `main/bridge/` | Pont UART ↔ ESP-NOW (ESP-01S) |
| `main/rover/` | Programme du rover (ESP32) et pilotes de l'IMU |
| `gui_lidar.py` | Visualisation LiDAR sur PC (Python, tkinter) |
| `get_mac_esp32/` | Utilitaire : affiche l'adresse MAC d'une carte, à recopier dans le code |
| `debug/` | Programmes de mise au point de chaque carte |
| `docs/` | Rapport de projet |

## Mise en route

1. Téléverser `get_mac_esp32` sur l'ESP32 et sur l'ESP-01S, puis reporter les adresses MAC dans
   `bridge.ino` et `rover.ino`.
2. Copier `main/rover/secrets.example.h` en `main/rover/secrets.h` et choisir un mot de passe Wi-Fi.
3. Téléverser `control.ino` sur la manette, `bridge.ino` sur l'ESP-01S et `rover.ino` sur l'ESP32.
   Bibliothèques Arduino : Adafruit GFX et Adafruit SSD1306.
4. Pour la vue LiDAR, connecter le PC au Wi-Fi `ECEPILOT`, puis lancer `python gui_lidar.py`.

## Équipe

- **Sacha Cogo** : tout le logiciel embarqué (manette, pont radio, rover)
- **Nathan Dabi** : visualisation LiDAR sur PC
- **Alexandre Loyer-Adnet** : PCB et modélisation 3D de la manette

## Crédits et licences

Les pilotes de l'IMU sont repris tels quels :
- `QMI8658.*` et `IMU.*`, fournis avec le WAVE ROVER de Waveshare, sous licence GPLv3
  (`main/rover/LICENSE_GPLv3.txt`) ;
- `AK09918.*`, de Seeed Technology, sous licence MIT (voir l'en-tête des fichiers).
