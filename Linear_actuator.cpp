// ============================================================
//  LinearActuator.cpp
//  BTS7960 motor driver for linear actuator
//
//  EN HIGH = driver enabled, EN LOW = disabled
//  LPWM → extend direction PWM
//  RPWM → retract direction PWM
//
//  Limit switches (INPUT_PULLUP):
//    LIMIT_EXTEND  — reads LOW when fully extended
//    LIMIT_RETRACT — reads LOW when fully retracted
// ============================================================w

#include "LinearActuator.hpp"
#include <Arduino.h>

// ---- Pin definitions ----
const int LEN  = 30;
const int REN  = 30;   // tied together — one pin enables both sides
const int LPWM = 46;
const int RPWM = 44;

// ---- Limit switch pins (change to your actual wiring) ----
// INPUT_PULLUP: switch connects pin to GND when triggered → reads LOW
const int LIMIT_EXTEND  = 35;
const int LIMIT_RETRACT = 37;

// ============================================================
//  SETUP
// ============================================================
void actuator_setup() {
  pinMode(LEN,  OUTPUT);
  pinMode(REN,  OUTPUT);
  pinMode(LPWM, OUTPUT);
  pinMode(RPWM, OUTPUT);

  // Start disabled
  digitalWrite(LEN, LOW);
  digitalWrite(REN, LOW);

  pinMode(LIMIT_EXTEND,  INPUT_PULLUP);
  pinMode(LIMIT_RETRACT, INPUT_PULLUP);
}

// ============================================================
//  INTERNAL HELPERS
// ============================================================
static void enableDriver() {
  digitalWrite(LEN, HIGH);
  digitalWrite(REN, HIGH);
}

static void disableDriver() {
  digitalWrite(LEN, LOW);
  digitalWrite(REN, LOW);
}

// ============================================================
//  MANUAL CONTROL
//  Called directly from controller buttons (L2/R2)
//  Caller must check limit switches before calling
// ============================================================
void extend() {
  if (digitalRead(LIMIT_EXTEND) == LOW) {
    // Already at full extend — do not move
    stopActuator();
    return;
  }
  enableDriver();
  analogWrite(LPWM, 255);
  analogWrite(RPWM, 0);
}

void retract() {
  if (digitalRead(LIMIT_RETRACT) == LOW) {
    // Already at full retract — do not move
    stopActuator();
    return;
  }
  enableDriver();
  analogWrite(LPWM, 0);
  analogWrite(RPWM, 255);
}

void stopActuator() {
  analogWrite(LPWM, 0);
  analogWrite(RPWM, 0);
  disableDriver();
}

// Safe direction change — always stop briefly before reversing
void changeDirectionDelay() {
  stopActuator();
  delay(300);
}

// ============================================================
//  AUTONOMOUS CONTROL
//
//  extend_auto(durationMs)  — extend for up to durationMs ms
//  retract_auto(durationMs) — retract for up to durationMs ms
//
//  Both stop immediately if the corresponding limit switch
//  triggers before the duration expires.
//
//  Usage:
//    extend_auto(3000);    // extend for up to 3 seconds
//    retract_auto(3000);   // retract for up to 3 seconds
// ============================================================
void extend_auto(unsigned long durationMs) {
  if (digitalRead(LIMIT_EXTEND) == LOW) {
    Serial.println("Actuator: already at full extend");
    return;
  }

  Serial.print("Actuator: extending for ");
  Serial.print(durationMs);
  Serial.println("ms");

  enableDriver();
  analogWrite(LPWM, 255);
  analogWrite(RPWM, 0);

  unsigned long startTime = millis();

  // Run until duration expires OR limit switch triggers
  while (millis() - startTime < durationMs) {
    if (digitalRead(LIMIT_EXTEND) == LOW) {
      Serial.println("Actuator: extend limit reached");
      break;
    }
  }

  stopActuator();
  Serial.println("Actuator: extend done");
}

void retract_auto(unsigned long durationMs) {
  if (digitalRead(LIMIT_RETRACT) == LOW) {
    Serial.println("Actuator: already at full retract");
    return;
  }

  Serial.print("Actuator: retracting for ");
  Serial.print(durationMs);
  Serial.println("ms");

  enableDriver();
  analogWrite(LPWM, 0);
  analogWrite(RPWM, 255);

  unsigned long startTime = millis();

  while (millis() - startTime < durationMs) {
    if (digitalRead(LIMIT_RETRACT) == LOW) {
      Serial.println("Actuator: retract limit reached");
      break;
    }
  }

  stopActuator();
  Serial.println("Actuator: retract done");
}