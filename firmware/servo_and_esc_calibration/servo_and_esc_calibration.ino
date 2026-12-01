/*
 * Bionic Flying Duck Robot - Bench Servo Centering & ESC Calibration Sketch
 * Authors: Mouhamed Boughrara & Adem Armani
 *
 * Flash BEFORE attaching tail pushrod linkages (P12) to center Elevator (GPIO17)
 * and Rudder (GPIO18) MG90S servos at cruise neutral, and hold ESC (GPIO16) safe at 1000 us.
 */
#include <Arduino.h>
#include <ESP32Servo.h>

Servo escMotor, servoElev, servoRudd;

void setup() {
  Serial.begin(115200);
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);

  escMotor.setPeriodHertz(50);
  escMotor.attach(16, 1000, 2000);
  escMotor.writeMicroseconds(1000); // Safe stop pulse

  servoElev.setPeriodHertz(50);
  servoElev.attach(17, 500, 2500);
  servoElev.write(94); // +4.2 deg horizontal cruise elevator trim

  servoRudd.setPeriodHertz(50);
  servoRudd.attach(18, 500, 2500);
  servoRudd.write(90); // 0.0 deg neutral rudder heading

  Serial.println("Servos centered (Elev=94 deg, Rudd=90 deg) & ESC held at 1000 us.");
}

void loop() {
  delay(500);
}
