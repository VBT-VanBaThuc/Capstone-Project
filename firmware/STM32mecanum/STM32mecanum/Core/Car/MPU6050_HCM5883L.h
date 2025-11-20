#ifndef __MPU6050_HMC5883L_H
#define __MPU6050_HMC5883L_H

#include "stm32f1xx_hal.h"
#include "math.h"
#include <stdbool.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#define RAD2DEG 57.2957795131f
#define DEG2RAD 0.01745329252f

#endif

// ===================== I2C Address =====================
#define MPU6050_ADDR      (0x68 << 1 )
#define HMC5883L_ADDR     (0x1E	<< 1 )

// ===================== MPU6050 Registers =====================
#define SMPLRT_DIV_REG 			0x19
#define GYRO_CONFIG_REG 		0x1B
#define ACCEL_CONFIG_REG 		0x1C
#define ACCEL_XOUT_H_REG 		0x3B
#define TEMP_OUT_H_REG 			0x41
#define GYRO_XOUT_H_REG 		0x43
#define PWR_MGMT_1_REG 			0x6B
#define WHO_AM_I_REG 				0x75

#define ACCEL_CONFIG_REG_2 	0x1D
#define CONFIG_REG 					0x1A

// ===================== HMC5883L Registers =====================
#define CONFIG_A_REG        0x00
#define CONFIG_B_REG        0x01
#define MODE_REG            0x02
#define DATA_OUT_X_MSB_REG  0x03
#define DATA_OUT_X_LSB_REG  0x04
#define DATA_OUT_Z_MSB_REG  0x05
#define DATA_OUT_Z_LSB_REG  0x06
#define DATA_OUT_Y_MSB_REG  0x07
#define DATA_OUT_Y_LSB_REG  0x08
#define STATUS_REG          0x09
#define IDENT_A_REG         0x0A
#define IDENT_B_REG         0x0B
#define IDENT_C_REG         0x0C


// ===================== HMC5883L Configuration Values =====================
#define CONFIG_A_8AVG_15HZ     0x70  // 8 samples averaged, 15Hz data rate
#define CONFIG_B_GAIN_1090     0x20  // Gain setting: +/-1.3 Gauss
#define MODE_CONTINUOUS        0x00  // Continuous measurement mode

#define HMC5883L_TIMEOUT       100   // I2C Timeout (ms)
#define timeOut  100

// ===================== Data Structs =====================
typedef struct {
	int16_t Accel_X_RAW;
	int16_t Accel_Y_RAW;
	int16_t Accel_Z_RAW;

	float Ax;
	float Ay;
	float Az;

	int16_t Gyro_X_RAW;
	int16_t Gyro_Y_RAW;
	int16_t Gyro_Z_RAW;

	float Gx;
	float Gy;
	float Gz;

	float Temp;
} MPU6050_Raw;

typedef struct {
  int16_t Mag_X_RAW;
	int16_t Mag_Y_RAW;
	int16_t Mag_Z_RAW;

	float Mx;
	float My;
	float Mz;
} HMC5883L_Raw;

typedef struct {
	float TempdegC;

	float Pitch_Accel;
	float Row_Accel;

	float Pitch_Gyro;
	float Row_Gyro;
	float Yaw_Gyro;

	float Pitch;
	float Row;
	float Yaw;
} MPU6050_Data;

// ===================== Function Prototypes =====================
void MPU6050_Init(void);
void MPU6050_Read_Data(MPU6050_Raw *Raw);
void MPU6050_Read_Angle(MPU6050_Data *Angle);
void Calibrate_Gyro(void);
void Calibrate_Magnetometer(uint32_t duration_ms);
bool HMC5883L_Init(void);
void HMC5883L_Read_Data(HMC5883L_Raw *Raw);
bool MPU6050_Bypass_Enable(void);

// ===================== High-Level Functions =====================
void MPU6050_HMC5883L_Init_All(void);
void MPU6050_HMC5883L_Read_All(MPU6050_Raw *mpu, HMC5883L_Raw *mag);

void PrepareDataForMadgwick(MPU6050_Raw *mpu, HMC5883L_Raw *mag,
                            float *gx, float *gy, float *gz,
                            float *ax, float *ay, float *az,
                            float *mx, float *my, float *mz);
#endif
