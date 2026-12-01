/*
 * ======================================================================================
 * Bionic Flying Duck Robot - Master Flight Controller Firmware
 * Authors: Mouhamed Boughrara & Adem Armani
 * Architecture: ESP32-WROOM-32 (Dual Core 240MHz, 3.3V Logic)
 * 
 * Hardware Mapping:
 *   - PIN 16: 30A BLHeli ESC Throttle PWM (Motor A2212 1000KV)
 *   - PIN 17: TowerPro MG90S Elevator Pitch Servo (Horizontal Tail)
 *   - PIN 18: TowerPro MG90S Rudder Yaw Servo (Vertical Fin)
 *   - PIN 19: A3144 Hall Effect Sensor (Crankshaft TDC Interrupt)
 *   - PIN 21: I2C SDA -> MPU-6050 6-DOF IMU
 *   - PIN 22: I2C SCL -> MPU-6050 6-DOF IMU
 *   - PIN 34: ADC1 CH6 -> Battery Voltage Divider (30k / 10k, Vbat/4)
 *   - PIN 2:  Status LED (System Armed - Blue)
 *   - PIN 4:  Status LED (Flapping Active - Green)
 *   - PIN 5:  Status LED / Buzzer (Low Battery Warning - Red)
 * ======================================================================================
 */

#include <Arduino.h>
#include <ESP32Servo.h>
#include <Wire.h>

// PIN DEFINITIONS
#define PIN_ESC_PWM         16
#define PIN_SERVO_ELEV      17
#define PIN_SERVO_RUDD      18
#define PIN_HALL_SYNC       19
#define PIN_I2C_SDA         21
#define PIN_I2C_SCL         22
#define PIN_BAT_SENSE       34
#define PIN_LED_ARM         2
#define PIN_LED_FLAP        4
#define PIN_LED_WARN        5

// ACTUATOR OBJECTS
Servo escMotor;
Servo servoElevator;
Servo servoRudder;

// FLIGHT PARAMETERS
const int THROTTLE_STOP    = 1000; // microseconds
const int THROTTLE_CRUISE  = 1650; // nominal 5.5 Hz flapping rate
const int THROTTLE_MAX     = 1900; // max climb rate

const int ELEV_NEUTRAL     = 94;   // degrees (+4.2 deg positive pitch trim)
const int RUDD_NEUTRAL     = 90;   // degrees (0.0 deg straight heading)

// STATE VARIABLES
bool systemArmed = false;
volatile unsigned long flapCount = 0;
volatile unsigned long lastFlapTime = 0;
volatile float currentFlapHz = 0.0;
float batteryVoltage = 12.0;

// HALL SENSOR INTERRUPT (Crankshaft TDC Detection)
void IRAM_ATTR onCrankTDC() {
  unsigned long now = micros();
  unsigned long dt = now - lastFlapTime;
  if (dt > 80000) { // software debounce (> 80ms => max 12.5 Hz)
    currentFlapHz = 1000000.0 / dt;
    flapCount++;
    lastFlapTime = now;
  }
}

// READ BATTERY VOLTAGE
float readBatteryVoltage() {
  int raw = analogRead(PIN_BAT_SENSE);
  // ADC range 0-4095 corresponds to 0-3.3V
  float vPin = (raw / 4095.0) * 3.30;
  // Voltage divider factor (30k + 10k) / 10k = 4.0
  float vBat = vPin * 4.0;
  return vBat;
}

// SETUP
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println(F("\n======================================================="));
  Serial.println(F("    BIONIC FLYING DUCK ROBOT - FLIGHT CONTROLLER v2.0  "));
  Serial.println(F("======================================================="));

  // Initialize LEDs & Buzzer
  pinMode(PIN_LED_ARM, OUTPUT);
  pinMode(PIN_LED_FLAP, OUTPUT);
  pinMode(PIN_LED_WARN, OUTPUT);
  digitalWrite(PIN_LED_ARM, LOW);
  digitalWrite(PIN_LED_FLAP, LOW);
  digitalWrite(PIN_LED_WARN, LOW);

  // Initialize Hall Sensor with Pull-up
  pinMode(PIN_HALL_SYNC, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_HALL_SYNC), onCrankTDC, FALLING);

  // Initialize I2C Bus for MPU-6050
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

  // Setup Servos
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servoElevator.setPeriodHertz(50);
  servoElevator.attach(PIN_SERVO_ELEV, 500, 2500);
  servoElevator.write(ELEV_NEUTRAL);

  servoRudder.setPeriodHertz(50);
  servoRudder.attach(PIN_SERVO_RUDD, 500, 2500);
  servoRudder.write(RUDD_NEUTRAL);

  // Setup ESC (Initial stop signal for safety arming)
  escMotor.setPeriodHertz(50);
  escMotor.attach(PIN_ESC_PWM, 1000, 2000);
  escMotor.writeMicroseconds(THROTTLE_STOP);

  Serial.println(F("[SETUP] ESC Armed with Stop Signal (1000us)."));
  Serial.println(F("[SETUP] Servos Centered at Cruise Trim."));
  Serial.println(F("[READY] Type 'ARM' to arm, 'FLAP' to fly, 'STOP' to disarm."));
}

// MAIN LOOP
void loop() {
  static unsigned long lastTelemetry = 0;
  unsigned long now = millis();

  // Read Battery
  batteryVoltage = 0.9 * batteryVoltage + 0.1 * readBatteryVoltage();
  if (batteryVoltage < 10.5 && batteryVoltage > 5.0) {
    digitalWrite(PIN_LED_WARN, HIGH); // Low Battery Warning!
  } else {
    digitalWrite(PIN_LED_WARN, LOW);
  }

  // Handle Serial Commands for Bench & Flight Testing
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "ARM") {
      systemArmed = true;
      digitalWrite(PIN_LED_ARM, HIGH);
      Serial.println(F("[STATUS] SYSTEM ARMED. Ready for flapping flight."));
    } else if (cmd == "STOP" || cmd == "DISARM") {
      systemArmed = false;
      escMotor.writeMicroseconds(THROTTLE_STOP);
      digitalWrite(PIN_LED_ARM, LOW);
      digitalWrite(PIN_LED_FLAP, LOW);
      Serial.println(F("[STATUS] MOTORS STOPPED. SYSTEM DISARMED."));
    } else if (cmd == "FLAP" || cmd == "CRUISE") {
      if (systemArmed) {
        Serial.println(F("[FLIGHT] Setting Cruise Throttle (5.5 Hz Flap Target)..."));
        escMotor.writeMicroseconds(THROTTLE_CRUISE);
        digitalWrite(PIN_LED_FLAP, HIGH);
      } else {
        Serial.println(F("[ERROR] Please type 'ARM' first!"));
      }
    } else if (cmd.startsWith("THROTTLE ")) {
      int val = cmd.substring(9).toInt();
      if (systemArmed && val >= 1000 && val <= 2000) {
        escMotor.writeMicroseconds(val);
        Serial.printf("[THROTTLE] Set to %d us\n", val);
      }
    } else if (cmd.startsWith("PITCH ")) {
      int deg = cmd.substring(6).toInt();
      servoElevator.write(constrain(deg, 60, 120));
      Serial.printf("[ELEVATOR] Set to %d deg\n", deg);
    } else if (cmd.startsWith("YAW ")) {
      int deg = cmd.substring(4).toInt();
      servoRudder.write(constrain(deg, 60, 120));
      Serial.printf("[RUDDER] Set to %d deg\n", deg);
    }
  }

  // Periodic Telemetry Reporting (every 500 ms)
  if (now - lastTelemetry >= 500) {
    lastTelemetry = now;
    Serial.printf("[TELEM] Bat: %.2fV | Flap Rate: %.1f Hz | Strokes: %lu | Armed: %s\n",
                  batteryVoltage, currentFlapHz, flapCount, systemArmed ? "YES" : "NO");
  }

  delay(10);
}
