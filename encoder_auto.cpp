#include "encoder.hpp"
#incldue "motor.hpp"
const long COUNTS_PER_REV = 1320;

const long INERTIA_COUNTS_L = 330;
const long INERTIA_COUNTS_R = 330;

const int INTERVALS = 10;
const long PULSES_PER_STEP = COUNTS_PER_REV / INTERVALS;

const int BASE_PWM_L = 150;
const int BASE_PWM_R = 150;

float Kp_L = 1.2;
float Ki_L = 0.05;
float Kd_L = 0.8;

float Kp_R = 1.2;
float Ki_R = 0.05;
float Kd_R = 0.8;

// LEFT
float pidIntegral_L = 0;
float pidLastError_L = 0;

// RIGHT
float pidIntegral_R = 0;
float pidLastError_R = 0;

float computePID_L(float expectedRate, float actualRate) {
  float error = expectedRate - actualRate;

  pidIntegral_L += error;
  float derivative = error - pidLastError_L;
  pidLastError_L = error;

  return (Kp_L * error) + (Ki_L * pidIntegral_L) + (Kd_L * derivative);
}

float computePID_R(float expectedRate, float actualRate) {
  float error = expectedRate - actualRate;

  pidIntegral_R += error;
  float derivative = error - pidLastError_R;
  pidLastError_R = error;

  return (Kp_R * error) + (Ki_R * pidIntegral_R) + (Kd_R * derivative);
}

void resetPID() {
  pidIntegral_L = 0;
  pidIntegral_R = 0;
  pidLastError_L = 0;
  pidLastError_R = 0;
}

void encodermove_auto(long targetPulses_L, long targetPulses_R, bool forward) {
  Serial.println("autonomous");
  if (autonomous && !wasAutonomous) {
    encodervalue_L = 0;
    encodervalue_R = 0;
  }
  wasAutonomous = 1;

  long effective_L = targetPulses_L - INERTIA_COUNTS_L;
  long effective_R = targetPulses_R - INERTIA_COUNTS_R;

  if (effective_L <= 0 || effective_R <= 0) return;

  encodervalue_L = 0;
  encodervalue_R = 0;

  resetPID();

  long totalSteps = min(effective_L, effective_R) / PULSES_PER_STEP;

  pwm_left = BASE_PWM_L;
  pwm_right = BASE_PWM_R;

  long last_L = 0;
  long last_R = 0;

  // =========================
  // STEP LOOP
  // =========================
  for (int step = 0; step < totalSteps; step++) {

    long stepTarget = (step + 1) * PULSES_PER_STEP;

    unsigned long stepStart = millis();

    pwm_left = forward ? pwm_left : -pwm_left;
    pwm_right = forward ? pwm_right : -pwm_right;
    motor_run();

    while (true) {

      long count_L = encodervalue_L;
      long count_R = encodervalue_R;

      if (count_L >= stepTarget && count_R >= stepTarget)
        break;
    }

    // =========================
    // SPEED MEASUREMENT
    // =========================
    unsigned long stepTime = millis() - stepStart;

    long pulses_L = encodervalue_L - last_L;
    long pulses_R = encodervalue_R - last_R;

    last_L = encodervalue_L;
    last_R = encodervalue_R;

    // WRONG — integer division, result is always 0
    float actual_L = pulses_L / stepTime;

    // CORRECT
    float actual_L = (float)pulses_L / stepTime;
    float actual_R = (float)pulses_R / stepTime;
    float expected = (float)PULSES_PER_STEP / stepTime;

    // =========================
    // PID UPDATE
    // =========================
    float pid_L = computePID_L(expected, actual_L);
    float pid_R = computePID_R(expected, actual_R);

    pwm_left = constrain(pwm_left + pid_L * 20, 40, 255);
    pwm_right = constrain(pwm_right + pid_R * 20, 40, 255);
  }
