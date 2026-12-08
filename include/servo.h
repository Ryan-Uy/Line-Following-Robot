#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

#define SERVO_STOP_US 1500U
#define SERVO_MIN_US  1280U
#define SERVO_MAX_US  1720U

void Servo_Init(void);
void Servo_SetLeftPulse(uint16_t pulse_us);
void Servo_SetRightPulse(uint16_t pulse_us);
void Servo_Stop(void);
uint16_t Servo_GetLeftPulse(void);
uint16_t Servo_GetRightPulse(void);

#endif