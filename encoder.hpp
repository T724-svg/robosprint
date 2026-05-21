#ifndef ENCODER_HPP
#define ENCODER_HPP

extern int pwm_left;
extern int pwm_right;
extern bool wasAutonomous;
extern volatile long encodervalue_L;
extern volatile long encodervalue_R;

void encoder_setup();
void isEncoderLeft();
void isEncoderRight();
void resetEncoder();
void encoder_pid();

#endif