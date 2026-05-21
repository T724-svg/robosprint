#include "controller.hpp"
#include "motor.hpp"
#include "encoder.hpp"
#include "encoder_auto.hpp"
#include "stepper_motor.hpp"
#include "LinearActuator.hpp"

void setup() {
  controller_setup();
  motor_setup();
  encoder_setup();
  stepper_setup();
  actuator_setup(); 
}

void loop() {
  controller_feedback();  // reads PS2, handles button logic

  if (autonomous) {
    // ============================================================
    //  AUTONOMOUS SEQUENCE
    //  Add or reorder steps here to change the sequence.
    //  Each function blocks until complete then moves to next.
    // ============================================================

    // 1. Drive forward 1 revolution
    encodermove_auto(1320, 1320, true);

    // 2. Extend actuator (up to 3 seconds or until limit switch)
    extend_auto(3000);

    // 3. Rotate stepper 200 steps clockwise
    stepper_auto(200, true, 800);

    // 4. Retract actuator
    retract_auto(3000);

    // Sequence complete — return to manual
    autonomous = false;
    Serial.println("Autonomous sequence complete — returning to manual");

  } else {
    // ============================================================
    //  MANUAL MODE
    //  encoder_pid writes pwm_left/pwm_right with correction
    //  motor_run drives the pins
    //  Stepper and actuator handled inside controller_feedback()
    // ============================================================
    encoder_pid();
    motor_run();
  }
}