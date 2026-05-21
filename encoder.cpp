#include "Arduino.h"
#include "motor.hpp"
#define Encoder_L_A 18
#define Encoder_L_B 19
#define Encoder_R_A 20
#define Encoder_R_B 21

volatile long encodervalue_L = 0;
volatile long encodervalue_R = 0;
const int DEADBAND = 15;
const float Kp_straight = 0.5f;
bool wasDrivingStraight = 0;
bool wasAutonomous = 0;

void encoder_setup() {
  pinMode(Encoder_L_A, INPUT_PULLUP);
  pinMode(Encoder_L_B, INPUT_PULLUP);
  pinMode(Encoder_R_A, INPUT_PULLUP);
  pinMode(Encoder_R_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(Encoder_L_A), isEncoderLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(Encoder_L_B), isEncoderLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(Encoder_R_A), isEncoderRight, CHANGE);
  attachInterrupt(digitalPinToInterrupt(Encoder_R_B), isEncoderRight, CHANGE);
}

void isEncoderLeft() {
  encodervalue_L++;
}

void isEncoderRight() {
  encodervalue_R++;
}

void resetEncoder() {
  noInterrupts();
  encodervalue_L = 0;
  encodervalue_R = 0;
  interrupts();
}

void encoder_pid() {
  if (!autonomous) {
    wasAutonomous = 0;
    bool goForward = (pwm_left > DEADBAND && pwm_right > DEADBAND);
    bool goBackward = (pwm_left < -DEADBAND && pwm_right < -DEADBAND);
    bool drivingStraight = (goForward || goBackward);

    if (drivingStraight && !wasDrivingStraight) {
      resetEncoder();
    }
    wasDrivingStraight = drivingStraight;
    if (drivingStraight) {
      long snapL, snapR;
      noInterrupts();
      snapL = encodervalue_L;
      snapR = encodervalue_R;
      interrupts();

      long encError = snapL - snapR;
      int correction = (int)(Kp_straight * (float)encError);

      pwm_left -= correction;
      pwm_right += correction;

      // Keep PWM inside safe range (preserve original sign for direction)
      pwm_left = constrain(pwm_left, -128, 128);
      pwm_right = constrain(pwm_right, -128, 128);
    }
    if (abs(demand_left) < DEADBAND && abs(demand_right) < DEADBAND) {
      pwm_left = 0;
      pwm_right = 0;
    }
  }
}
