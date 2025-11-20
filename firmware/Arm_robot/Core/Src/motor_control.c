#include "motor_control.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim1;

void Set_speed_DC_motor(uint8_t channel, float base_duty_percent)
{
	float final_duty = 0.0f;
  uint32_t pulse_value = 0;
	
	TIM_HandleTypeDef *select_channel;
	uint16_t GPIO_pin;
	
	uint8_t dir_forward = 1;
	uint8_t dir_backward = 0;
	
	switch (channel)	
	{

		case 2:
			select_channel = &htim2;
			GPIO_pin = GPIO_PIN_10;
			dir_forward = 0;
			dir_backward = 1;
			break;
		case 3:
			select_channel = &htim3;
			GPIO_pin = GPIO_PIN_11;
			dir_forward = 0;
			dir_backward = 1;
			break;
	}
	
	
	if (base_duty_percent <0) //quay ngh?ch
	{
	
		HAL_GPIO_WritePin(GPIOA, GPIO_pin, dir_backward);
		base_duty_percent = -base_duty_percent;
		final_duty = 100.0f  - base_duty_percent;
		
	}
	else
	{
			HAL_GPIO_WritePin(GPIOA, GPIO_pin, dir_forward);
		//HAL_GPIO_WritePin(GPIOA, GPIO_pin, 1);]
		final_duty = base_duty_percent;
	}
	
	pulse_value = (uint32_t)((final_duty / 100.0f) * (htim2.Init.Period + 1));
	
	if (pulse_value > htim2.Init.Period) {
        pulse_value = htim2.Init.Period;
    }

    __HAL_TIM_SET_COMPARE(select_channel, TIM_CHANNEL_1, pulse_value);		


}


void Set_speed_stepper_motor(int32_t frequency)
{
	TIM_HandleTypeDef *select_channel;
			
	uint32_t new_ARR = 7999 ;
	if (frequency <0)
	{
		HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, 0);
		frequency = -frequency;
	}
	else
	{
			HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, 1);
	}
		

	if (frequency == 0)
	{
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
	}
	else
	{
		if ((frequency >0) && (frequency <=2000))
		{
			uint32_t timer_clock = 1000000; // 1 MHz (prescaler = 71)
      new_ARR = (timer_clock / frequency) - 1;
		}
		else
		{
			uint32_t timer_clock = 1000000; // 1 MHz (prescaler = 71)
      new_ARR = (timer_clock / 2000) - 1;
		}
		
		
		__HAL_TIM_SET_AUTORELOAD(&htim1, new_ARR);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, new_ARR / 2);		

	}
}