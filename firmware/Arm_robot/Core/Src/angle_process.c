#include "angle_process.h"
#include "sensor_as5600.h"

static float prev_angle1 = 0;
static float prev_angle2 = 0;
static float prev_angle3 = 0;

static int16_t rotation_count1 = 0;
static int16_t rotation_count2 = 0;
static int16_t rotation_count3 = 0;

static float offset1 = -68.0;
static float offset2 = -4.5;
static float offset3 = 9.0;




	


float Get_AS5600_Angle_Degree(I2C_HandleTypeDef *hi2c, uint8_t channel) 
{
		int16_t delta;
	
	
		PCA9548A_Select_Channel(hi2c, channel);
		uint16_t current_angle = AS5600_Read_RawAngle(hi2c);
		
		switch (channel)
		{
			case 0x07:
				delta = current_angle - prev_angle1;
				
				 if (delta < -2048) {  
							rotation_count1++;
					}
					
					else if (delta > 2048) {  
							rotation_count1--;
					}
					prev_angle1 = current_angle;
					return (rotation_count1 * 360.0 + (current_angle * 360.0) / 4096.0) + offset1;
					
					
			case 0x06:
				delta = current_angle - prev_angle2;
			
				 if (delta < -2048) {  
							rotation_count2++;
					}
					
					else if (delta > 2048) {  
							rotation_count2--;
					}
					prev_angle2 = current_angle;
					return (rotation_count2 * 360.0 + (current_angle * 360.0) / 4096.0) + offset2; 
					
					
			case 0x05:
				delta = current_angle - prev_angle3;
		
				
				 if (delta < -2048) {  
							rotation_count3++;
					}
					
					else if (delta > 2048) {  
							rotation_count3--;
					}
					prev_angle3 = current_angle;
					return (rotation_count3 * 360.0 + (current_angle * 360.0) / 4096.0) + offset3;
				
					
			default:
				return 0;
		}
}

void Angle_Reset(uint8_t channel)
{
	switch (channel)
	{
		case 0x07:
			rotation_count1 = -2;
			break;
		
		case 0x06:
			rotation_count2 = 1;
			break;
		
		case 0x05:
			rotation_count3 = 2;
			break;
		
	}
		
}