#include "sensor_as5600.h"


HAL_StatusTypeDef PCA9548A_Select_Channel(I2C_HandleTypeDef *hi2c, uint8_t channel)
{
	uint8_t data = (1<<channel);

	return HAL_I2C_Master_Transmit(hi2c, PCA9548A_ADDR, &data, 1, 5);
}


uint16_t AS5600_Read_RawAngle(I2C_HandleTypeDef *hi2c)
{
	uint8_t buffer[2] = {0};
	
	if (HAL_I2C_Mem_Read(hi2c, AS5600_ADDR, AS5600_RAW_ANGLE, 1, buffer, 2, 5) != HAL_OK)
		return 0xFFFF;
	
	return (((uint16_t)buffer[0]<<8)|buffer[1]) & 0x0FFF;
	
}

float AS5600_Get_Angle_Degree(I2C_HandleTypeDef *hi2c)
{
	uint16_t raw_angle = AS5600_Read_RawAngle(hi2c);
	if (raw_angle == 0xFFFF) 
		return -1.0f;
	
	return (raw_angle*360.0f/4096.0f);
	
}


