#ifndef MADGWICK_FILTER_H
#define MADGWICK_FILTER_H

#include "stm32f1xx_hal.h"
#include <math.h>
#include "MPU6050_HCM5883L.h"

// const
#define RAD2DEG 57.2957795131f
#define DEG2RAD 0.01745329252f
#define sampleFreq	200.0f

// Sensor data
extern MPU6050_Raw mpu_data;
extern HMC5883L_Raw mag_data;
extern float heading_deg;
extern float gx, gy, gz, ax, ay, az, mx, my, mz;
extern float pitch, roll, yaw;

// Yaw correction
extern float yaw_offset;
extern float yaw_corrected;

// ===================== bien toan cuc ======================
// Quaternion dùng de luu trang thái
extern float q0, q1, q2, q3;

// ===================== Ham xu ly ======================
// Hàm cap nhat Madgwick bang Accel + Gyro + Magnetometer
void MadgwickAHRSupdate(float gx, float gy, float gz,
                        float ax, float ay, float az,
                        float mx, float my, float mz);

// Ham cap nhat Madgwick chi dùng Accel + Gyro (không dùng tu ke)
void MadgwickAHRSupdateIMU(float gx, float gy, float gz,
                           float ax, float ay, float az);

// Hàm chuyen quaternion sang Euler angle (Pitch, Roll, Yaw)
void GetOrientation(float* pitch, float* roll, float* yaw);
float invSqrt(float x);

#endif
