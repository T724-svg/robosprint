#include "controller.hpp"

#define MOTOR_L_ENABLE 5
#define MOTOR_L_PWM1 6
#define MOTOR_L_PWM2 7

#define MOTOR_R_ENABLE 2
#define MOTOR_R_PWM1 4
#define MOTOR_R_PWM2 3

int pwm_left = 0;
int pwm_right = 0;

void motor_setup() {
  pinMode(MOTOR_L_ENABLE, OUTPUT);
  pinMode(MOTOR_L_PWM1, OUTPUT);
  pinMode(MOTOR_L_PWM2, OUTPUT);

  pinMode(MOTOR_R_ENABLE, OUTPUT);
  pinMode(MOTOR_R_PWM1, OUTPUT);
  pinMode(MOTOR_R_PWM2, OUTPUT);

  digitalWrite(MOTOR_L_ENABLE, LOW);
  digitalWrite(MOTOR_R_ENABLE, LOW);
}

void motor_run() {
  if (pwm_left >= 0) {
    analogWrite(MOTOR_L_PWM1, pwm_left);
    analogWrite(MOTOR_L_PWM2, 0);
  }
  if (pwm_left < 0) {
    analogWrite(MOTOR_L_PWM1, 0);
    analogWrite(MOTOR_L_PWM2, pwm_left);
  }
  if (pwm_right >= 0) {
    analogWrite(MOTOR_R_PWM1, pwm_right);
    analogWrite(MOTOR_R_PWM2, 0);
  }
  if (pwm_right < 0) { 
    analogWrite(MOTOR_R_PWM1, 0);
    analogWrite(MOTOR_R_PWM2, pwm_right);
  }
}