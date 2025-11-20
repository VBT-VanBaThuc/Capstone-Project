#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H


#define DIR_PORT GPIOA
#define DIR_PIN  GPIO_PIN_9

#include "stm32f1xx_hal.h"
void Set_speed_DC_motor(uint8_t channel, float base_duty_percent);
void Set_speed_stepper_motor(int32_t frequency);
#endif