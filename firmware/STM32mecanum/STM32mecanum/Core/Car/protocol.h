/*
 * protocol.h
 */

#ifndef CAR_PROTOCOL_H_
#define CAR_PROTOCOL_H_
#include "stm32f1xx_hal.h"
#define PROTOCOL_BUFFER_SIZE 255
#define HX_CMD_LEN 15
typedef struct _RobotRecevie_t
{
	uint8_t rxBuffer[PROTOCOL_BUFFER_SIZE];  // raw Buffer
	uint8_t len;
	float vx;
	float vy;
	float omega;
} RobotReceive_t;

typedef struct _RobotSend_t
{
	uint8_t txBuffer[PROTOCOL_BUFFER_SIZE];
	uint8_t len;
	float motorFeedbackSpd[4];  // rpm
	float motorReqSpd[4];  // rpm
//	float vx;
//	float vy;
//	float omega;
	// resevered
} RobotSend_t;

typedef struct
{
    float x;
    float y;
    float theta;
    uint8_t txBuffer[20]; // M?t buffer d? l?n cho gói tin
    uint8_t len;
} OdometrySend_t;

typedef struct {
    float vx;
    float vy;
    float theta; // V?n c?n góc yaw
    uint8_t txBuffer[20];
    uint8_t len;
} VelocitySend_t;

typedef struct {
    uint8_t txBuffer[15]; // Gi? kích thu?c 15 bytes cho nh?t quán
    uint8_t len;
    float vx;       // V?n t?c th?ng x (body frame) t? encoder
    float vy;       // V?n t?c th?ng y (body frame) t? encoder
    float omega_z;  // V?n t?c góc z (yaw rate) t? gyro
} VelocityFeedback_t;

extern RobotReceive_t receiver;
extern VelocitySend_t velSender;

extern OdometrySend_t odomSender;
extern RobotSend_t uart6Sender;

extern VelocityFeedback_t velFeedbackSender;

uint8_t decodeCommand(RobotReceive_t* recevier);
uint8_t encodeFeedback(RobotSend_t* fdbk);
void sendOdometryFeedback(OdometrySend_t* odom, UART_HandleTypeDef* huart);
void sendVelocityFeedback(VelocityFeedback_t* vel_feedback, UART_HandleTypeDef* huart);

#endif /* CAR_PROTOCOL_H_ */
