/*
 * encoder.h
 */

#ifndef CAR_ENCODER_H_
#define CAR_ENCODER_H_

#include "stm32f1xx_hal.h"
//
#define ENCODER_WINDOW_LEN 8
#define EDGE_PSC 2 
#define HALL_MAG_NUM 11  
#define MOTOR_RATIO 90  
// 
#define ENCODER_A_LEVEL                     PB3
#define ENCODER_A_TRIGGLE                   PB15
#define ENCODER_A_LINE                      EXTI_Line15
#define ENCODER_A_PULSE_NUMBER_PER_1M       HALL_MAG_NUM*MOTOR_RATIO*EDGE_PSC
#define ENCODER_A_DIR                       1
#define ENCODER_A_INDEX                     0U

#define ENCODER_B_LEVEL                     PB4
#define ENCODER_B_TRIGGLE                   PB14
#define ENCODER_B_LINE                      EXTI_Line14
#define ENCODER_B_PULSE_NUMBER_PER_1M       HALL_MAG_NUM*MOTOR_RATIO
#define ENCODER_B_DIR                       0
#define ENCODER_B_INDEX                     1U

#define ENCODER_C_LEVEL                     PB5
#define ENCODER_C_TRIGGLE                   PB13
#define ENCODER_C_LINE                      EXTI_Line13
#define ENCODER_C_PULSE_NUMBER_PER_1M       HALL_MAG_NUM*MOTOR_RATIO
#define ENCODER_C_DIR                       1
#define ENCODER_C_INDEX                     2U

#define ENCODER_D_LEVEL                     PA11
#define ENCODER_D_TRIGGLE                   PB12
#define ENCODER_D_LINE                      EXTI_Line12
#define ENCODER_D_PULSE_NUMBER_PER_1M       HALL_MAG_NUM*MOTOR_RATIO
#define ENCODER_D_DIR                       0
#define ENCODER_D_INDEX                     3U

typedef struct _Encoder_t
{
	float rpm;
	int32_t counter;
	//int32_t avgCounter;
	int32_t queue[10];  // history
	uint8_t len;  // queue length
	float xr_phase;
} Encoder;

extern Encoder encoders[4];
void InitEncoders();
void updateMotorSpeed(uint8_t triggle_time_ms);

#endif /* CAR_ENCODER_H_ */
