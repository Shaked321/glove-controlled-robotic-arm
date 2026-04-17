# Glove-Controlled Robotic Arm — Final Project

Final-year engineering project: a robotic arm that mirrors the motion of a
sensor-equipped glove. The glove uses an IMU and flex sensors; the arm is
driven by servo motors. A Python GUI connects to both devices and handles
calibration, live run, and wiring checks.

## Hardware

- **Glove** — microcontroller (Arduino) + IMU + flex sensors
- **Arm** — microcontroller (Arduino) + servo motors

## Software structure

```
Final Project Codes/
├── glove_code/glove_code.ino        Firmware for the glove MCU
├── Arm_code/Arm_code.ino            Firmware for the arm MCU
├── glove_arm_control/               Python control application
│   ├── gui_v1_main.py               Main GUI entrypoint
│   ├── gui_screen_connections.py    Serial/device connection screen
│   ├── gui_screen_calibration.py    Calibration screen
│   ├── gui_screen_run.py            Live run screen
│   ├── imu_flex_processing.py       IMU + flex sensor signal processing
│   ├── glove_io.py                  Glove serial I/O
│   ├── arm_io.py                    Arm serial I/O
│   └── config.py                    Configuration constants
├── requirements.txt                 Python dependencies
└── RUN_ROBOTIC_ARM.bat              Windows launcher
```

## Running

1. Flash `glove_code.ino` to the glove MCU and `Arm_code.ino` to the arm MCU.
2. Install Python deps: `pip install -r Final\ Project\ Codes/requirements.txt`
3. On Windows, double-click `RUN_ROBOTIC_ARM.bat` — or run
   `python -m glove_arm_control.gui_v1_main`.

## Documents

- `ספר פרוייקט גמר שקד ג'נח ושחר קניאס.pdf` — final project book
- `מצגת פרויקט סוף- זרוע רובוטית.pptx` — final presentation

## Team

Shaked Janach & Shahar Kanias
