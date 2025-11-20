/*
 * protocol.c
 */
#include "protocol.h"
#include <string.h>
RobotReceive_t receiver;
RobotSend_t uart6Sender;
OdometrySend_t odomSender;
VelocityFeedback_t velFeedbackSender;

/**
 * 0xFF 0XFE (Header)
 * vx vy vz(int16_t ,x1000) 0xFF
 */
uint8_t decodeCommand(RobotReceive_t*receiver ) {
    if (receiver->len != HX_CMD_LEN) return 255;
    if (receiver->rxBuffer[0]!=0xFF||receiver->rxBuffer[1]!=0xFE) return 254;
    if (receiver->rxBuffer[14]!=0xFF) return 253;

    uint32_t raw;
    float val;
    // vx
    memcpy(&raw, &receiver->rxBuffer[2], 4);
    memcpy(&val, &raw, 4);
    receiver->vx = val / 1000.0f;
    // vy
    memcpy(&raw, &receiver->rxBuffer[6], 4);
    memcpy(&val, &raw, 4);
    receiver->vy = val / 1000.0f;
    // omega
    memcpy(&raw, &receiver->rxBuffer[10], 4);
    memcpy(&val, &raw, 4);
    receiver->omega = val / 1000.0f;

    return 0;
}

VelocitySend_t velSender;
void sendVelocityFeedback(VelocityFeedback_t* vel_feedback, UART_HandleTypeDef* huart)
{
    // Header:  0xFC 0xFD (2 bytes) - Dùng header mới để phân biệt
    // Payload: vx (float), vy (float), omega_z (float) (12 bytes)
    // Footer:  0xFC (1 byte)
    // Tổng cộng: 15 bytes
		vel_feedback->len = 15;
    // Đóng gói Header mới
    vel_feedback->txBuffer[0] = 0xFC;
    vel_feedback->txBuffer[1] = 0xFD;
    memcpy(&vel_feedback->txBuffer[2], &vel_feedback->vx, sizeof(float));       // vx
    memcpy(&vel_feedback->txBuffer[6], &vel_feedback->vy, sizeof(float));       // vy
    memcpy(&vel_feedback->txBuffer[10], &vel_feedback->omega_z, sizeof(float)); // omega_z
    // Đóng gói Footer mới
    vel_feedback->txBuffer[14] = 0xFC;
		// Gửi gói tin
    HAL_UART_Transmit(huart, vel_feedback->txBuffer, vel_feedback->len, 10);}

uint8_t encodeFeedback(RobotSend_t* fdbk)
{
    const uint8_t numMotors = 4;
    const uint8_t numFloats = numMotors * 2;       // 4 yêu cầu + 4 phản hồi
    const uint8_t headerSize = 3;                  // 2 byte header + 1 byte count
    const uint8_t footerSize = 1;                  // 1 byte footer

    // Tổng độ dài = headerSize + numFloats * sizeof(float) + footerSize
    fdbk->len = headerSize + numFloats * sizeof(float) + footerSize;

    // 1) Header
    fdbk->txBuffer[0] = 0xFF;
    fdbk->txBuffer[1] = 0xFE;
    fdbk->txBuffer[2] = numFloats;  // 8 giá trị float

    // 2) Copy 4 float motorReqSpd vào vị trí bắt đầu payload
    memcpy(&fdbk->txBuffer[3],
           fdbk->motorReqSpd,
           numMotors * sizeof(float));

    // 3) Copy 4 float motorFeedbackSpd ngay sau
    memcpy(&fdbk->txBuffer[3 + numMotors * sizeof(float)],
           fdbk->motorFeedbackSpd,
           numMotors * sizeof(float));

    // 4) Footer
    fdbk->txBuffer[fdbk->len - 1] = 0xFF;

    return 0;
}
void sendOdometryFeedback(OdometrySend_t* odom, UART_HandleTypeDef* huart)
{
    // Header: 0xFA 0xFB (2 bytes)
    // Payload: x (float), y (float), theta (float) (12 bytes)
    // Footer: 0xFA (1 byte)
    // Tổng cộng: 15 bytes
    
    odom->len = 15;
    
    // Đóng gói Header
    odom->txBuffer[0] = 0xFA;
    odom->txBuffer[1] = 0xFB;
    
    memcpy(&odom->txBuffer[2], &odom->x, sizeof(float));      // Copy biến x
    memcpy(&odom->txBuffer[6], &odom->y, sizeof(float));      // Copy biến y
    memcpy(&odom->txBuffer[10], &odom->theta, sizeof(float)); // Copy biến theta
    
    // Đóng gói Footer
    odom->txBuffer[14] = 0xFA;
    
    // Gửi gói tin đã đóng gói qua UART.
    // Dùng HAL_UART_Transmit là đủ tốt, đơn giản và đáng tin cậy cho việc này.
    HAL_UART_Transmit(huart, odom->txBuffer, odom->len, 10);
}