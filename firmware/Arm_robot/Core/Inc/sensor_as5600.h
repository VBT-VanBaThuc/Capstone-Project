#ifndef SENSOR_AS5600_H
#define SENSOR_AS5600_H

#include "math.h"
#include "stm32f1xx_hal.h"


// thanh ghi AS5600
#define AS5600_ADDR (0x36<<1)
#define AS5600_RAW_ANGLE 0x0C



// IC MUX PCA9548A
#define PCA9548A_ADDR (0x70<<1)



HAL_StatusTypeDef PCA9548A_Select_Channel(I2C_HandleTypeDef *hi2c, uint8_t channel);
uint16_t AS5600_Read_RawAngle(I2C_HandleTypeDef *hi2c);
float AS5600_Get_Angle_Degree(I2C_HandleTypeDef *hi2c);

#endif