# ECE Pilote

[![Project Video](https://img.shields.io/badge/Watch%20the-Video-FF0000?style=for-the-badge&logo=youtube)](https://www.youtube.com/shorts/O5lwaRJpOnA)

A rover driven by a remote control built on a **custom PCB**, with an **ESP-NOW** radio link,
**LiDAR-based emergency stop (360°)** and **automatic gyroscope-guided turns**.

<table>
  <tr>
    <td align="center"><img src="docs/rover_piste.gif" height="360" alt="The rover driven on a track"><br><sub>Driving on the track</sub></td>
    <td align="center"><img src="docs/manette.jpg" height="360" alt="Remote control: custom PCB in its 3D-printed wheel"><br><sub>Remote: custom PCB in its 3D-printed wheel</sub></td>
    <td align="center"><img src="docs/rover_alerte.jpg" height="360" alt="LiDAR alert: the rover stops in front of an obstacle"><br><sub>LiDAR alert: red LED on the remote</sub></td>
  </tr>
</table>

## My role

**I developed all the embedded software of the project**, on three microcontrollers that talk to
each other:

- **Remote control (ATmega328P)**: joystick and buttons, OLED screen, buzzer, RGB LED, watchdog,
  and the frame protocol towards the radio bridge.
- **Radio bridge (ESP-01S)**: UART ↔ ESP-NOW gateway in both directions.
- **Rover (ESP32, FreeRTOS)**: motor control, LiDAR reading and emergency stop, speed estimation and
  precise turns with the IMU, Wi-Fi link to the PC. Five tasks spread over the two cores.

**Measured results**: stops 27.5 cm from an obstacle without touching it · LiDAR distance accurate
to 2 mm · speed within 3 % · turns within 2.5° of the target.

**Skills**: embedded C/C++ · ATmega328P · ESP32 and FreeRTOS · ESP-NOW, UART, I²C, UDP · LiDAR ·
IMU · oscilloscope testing

ING4 Embedded Systems engineering project, ECE Paris, 2026, team of three.
Full report (61 pages): [`docs/rapport_projet.pdf`](docs/rapport_projet.pdf).

## Architecture

```
 REMOTE (custom PCB)                                   ROVER (Waveshare WAVE ROVER, ESP32)
 ┌──────────────────────┐   UART    ┌──────────┐ ESP-NOW ┌──────────────────────────────────┐
 │ ATmega328P           │  9600 Bd  │ ESP-01S  │ ──────> │ ESP32 · FreeRTOS, 5 tasks        │
 │ joystick, 4 buttons  │ ────────> │ (radio   │         │ motors, 360° LiDAR, IMU, OLED    │
 │ OLED 128×64, buzzer, │ <──────── │  bridge) │ <────── │                                  │
 │ RGB LED, watchdog    │           └──────────┘ return  └───────────────┬──────────────────┘
 └──────────────────────┘                                                │ Wi-Fi (access point)
                                                                         │ UDP, port 8888
                                                                 ┌───────▼────────┐
                                                                 │ PC: LiDAR view │
                                                                 └────────────────┘
```

- **Uplink** (every 20 ms): joystick position and button state, in 4-byte frames
  `0xFF, x, y, buttons`.
- **Downlink**: rover speed, signal strength (RSSI) and obstacle alert, shown on the remote's screen.
  The LED turns green when the link is up and red when there is an obstacle, and the buzzer beeps at
  the start of each alert.

## Features

**Remote control**
- PCB designed by the team around an ATmega328P (schematic and routing in KiCad, soldering), with
  joystick, four buttons, OLED screen, buzzer and RGB LED. The ATmega is programmed directly over
  ISP.
- Bonus: a 3D-printed steering wheel around the remote.
- 500 ms watchdog: the remote restarts by itself if the program hangs.
- A stale value is never displayed: with no frame for 500 ms, the screen shows `--`.

**Rover**
- **LiDAR emergency stop**: a ±20° cone in front of the rover is checked on every turn of the LiDAR.
  Below 30 cm, going forward is blocked but reversing still works. An exit threshold at 40 cm
  prevents oscillation. A button turns this safety off.
- **Precise gyroscope turns**: 90° right, 90° left or a U-turn at the push of a button. The rover
  slows down near the target to limit overshoot, and the turn stops if the link is lost or the
  driver takes back control.
- **Link safety**: with no command for 500 ms, the motors go back to neutral.
- **Speed estimation** by integrating the accelerometer, with bias correction at rest.
- **FreeRTOS multitasking** on both ESP32 cores: LiDAR reading alone on one core; communication,
  commands, sensors and turns on the other. Shared data is protected by critical sections.
- One radio for two links: the PC's Wi-Fi access point and ESP-NOW share channel 1.

**LiDAR view on PC** (`gui_lidar.py`)
- Real-time radar with the safety cone, the alert and five ranges from 1 to 12 m.

## Test results

Each requirement was checked with a test protocol and a quantified criterion (details in the report).

| Test | Result |
|---|---|
| LiDAR emergency stop (30 cm threshold) | Stops at 27.5 cm without touching the obstacle; reversing still works |
| LiDAR distance vs tape measure | Error of 2 mm at most (criterion: 10 mm) |
| Speed estimated by the IMU | Within 3 % of the real speed |
| Automatic gyroscope turns | Error of 1.5° (90° right), 2.4° (90° left), 1.2° (U-turn) |
| Remote UART link (oscilloscope) | 9,600 bit/s, one frame every 20 ms, frames decoded correctly |
| OLED screen | I²C at 400 kHz, refreshed every 100 ms |
| ESP32 core allocation | LiDAR alone on core 1, driving and Wi-Fi on core 0 |

## Repository content

| Folder | Role |
|---|---|
| `main/control/` | Remote control program (ATmega328P) |
| `main/bridge/` | UART ↔ ESP-NOW bridge (ESP-01S) |
| `main/rover/` | Rover program (ESP32) and IMU drivers |
| `gui_lidar.py` | LiDAR visualisation on PC (Python, tkinter) |
| `get_mac_esp32/` | Utility: prints a board's MAC address, to copy into the code |
| `debug/` | Bring-up programs for each board |
| `docs/` | Project report |

## Getting started

1. Upload `get_mac_esp32` to the ESP32 and to the ESP-01S, then copy the MAC addresses into
   `bridge.ino` and `rover.ino`.
2. Copy `main/rover/secrets.example.h` to `main/rover/secrets.h` and choose a Wi-Fi password.
3. Upload `control.ino` to the remote, `bridge.ino` to the ESP-01S and `rover.ino` to the ESP32.
   Arduino libraries: Adafruit GFX and Adafruit SSD1306.
4. For the LiDAR view, connect the PC to the `ECEPILOT` Wi-Fi network, then run `python gui_lidar.py`.

## Team

- **Sacha Cogo**: all the embedded software (remote control, radio bridge, rover)
- **Nathan Dabi**: LiDAR visualisation on PC
- **Alexandre Loyer-Adnet**: PCB and 3D design of the remote control

## Credits and licences

The IMU drivers are used as is:
- `QMI8658.*` and `IMU.*`, supplied with the Waveshare WAVE ROVER, under the GPLv3 licence
  (`main/rover/LICENSE_GPLv3.txt`);
- `AK09918.*`, by Seeed Technology, under the MIT licence (see the file headers).

## License

GPLv3, see [`LICENSE`](LICENSE), because the rover firmware includes the GPLv3 IMU drivers
from Waveshare. Copyright (c) 2026 Sacha COGO, Nathan Dabi, Alexandre Loyer-Adnet.
