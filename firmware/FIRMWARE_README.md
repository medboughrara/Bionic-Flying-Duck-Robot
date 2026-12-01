# Bionic Duck Robot - ESP32 Firmware Guide

## 1. Requirements (Arduino IDE)
1. Install Arduino IDE (v2.0 or newer).
2. Install the ESP32 board package:
   - Go to **File -> Preferences -> Additional Board Manager URLs**:
   - Add: `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`
   - In **Tools -> Board -> Boards Manager**, search for `esp32` and install.
3. Install Library:
   - In **Tools -> Manage Libraries**, search for and install `ESP32Servo` by Kevin Harrington.

## 2. Flashing
1. Connect your ESP32-WROOM-32 via micro-USB or USB-C.
2. Select **Tools -> Board -> ESP32 Arduino -> ESP32 Dev Module**.
3. Select your serial COM port.
4. Open `bionic_duck_flight_controller.ino` and click **Upload**.

## 3. Serial Monitor Control
Open the Serial Monitor at **115200 baud**:
- Type `ARM` -> Arms the ESC safely with stop pulse.
- Type `FLAP` -> Ramps up flapping motor to 5.5 Hz cruise speed.
- Type `STOP` -> Immediately stops the motor and disarms.
- Type `PITCH <degrees>` -> Sets elevator trim (e.g., `PITCH 94` for cruise, `PITCH 110` for climb).
- Type `YAW <degrees>` -> Sets rudder trim (e.g., `YAW 90` straight, `YAW 80` left, `YAW 100` right).
