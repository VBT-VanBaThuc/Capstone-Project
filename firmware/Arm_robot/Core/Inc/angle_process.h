#ifndef ANGLE_PROCESS_H
#define ANGLE_PROCESS_H

#include "stm32f1xx_hal.h"

float Get_AS5600_Angle_Degree(I2C_HandleTypeDef *hi2c, uint8_t channel);
void Angle_Reset(uint8_t channel);


#endif