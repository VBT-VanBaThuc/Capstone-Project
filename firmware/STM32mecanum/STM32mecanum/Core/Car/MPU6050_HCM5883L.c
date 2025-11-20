#include "stm32f1xx_hal.h"
#include "MPU6050_HCM5883L.h"
#include "math.h"

extern I2C_HandleTypeDef hi2c2;

uint16_t timer = 0;
double dt;
int16_t samples = 0; //, gyro_x_offset, gyro_y_offset, gyro_z_offset;
int16_t gyro_x_offset = 0;
int16_t gyro_y_offset = 0;
int16_t gyro_z_offset = 0;
int16_t mag_offset_x, mag_offset_y, mag_offset_z;
#define MAG_OFFSET_X   35 
#define MAG_OFFSET_Y   80
#define MAG_OFFSET_Z   637
// ===================== MPU6050 Functions =====================
void MPU6050_Init(void)
{
	uint8_t check;
	uint8_t Data;

	HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, WHO_AM_I_REG, I2C_MEMADD_SIZE_8BIT, &check, 1, timeOut);
	if (check == 104)
	{
		Data = 0x01;
		HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, PWR_MGMT_1_REG, I2C_MEMADD_SIZE_8BIT, &Data, 1, timeOut);

		Data = 0x07;
		HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, SMPLRT_DIV_REG, I2C_MEMADD_SIZE_8BIT, &Data, 1, timeOut);

		Data = 0x08;
		HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, ACCEL_CONFIG_REG, I2C_MEMADD_SIZE_8BIT, &Data, 1, timeOut);

		Data = 0x05;
		HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, ACCEL_CONFIG_REG_2, I2C_MEMADD_SIZE_8BIT, &Data, 1, timeOut);

		Data = 0x00;
		HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, GYRO_CONFIG_REG, I2C_MEMADD_SIZE_8BIT, &Data, 1, timeOut);

		Data = 0x05;
		HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, CONFIG_REG, I2C_MEMADD_SIZE_8BIT, &Data, 1, timeOut);
	}
}

#define GYRO_CALIBRATION_SAMPLES 3000
void Calibrate_Gyro(void) {
    uint8_t Rec_Data[6];
    // Dùng ki?u int32_t d? tránh b? tràn s? khi c?ng d?n 2000 l?n
    int32_t gyro_x_sum = 0;
    int32_t gyro_y_sum = 0;
    int32_t gyro_z_sum = 0;
    
    // Ð?c và c?ng d?n các giá tr? thô t? Gyro
    for (int i = 0; i < GYRO_CALIBRATION_SAMPLES; i++) {
        HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, GYRO_XOUT_H_REG, I2C_MEMADD_SIZE_8BIT, Rec_Data, 6, 100);
        
        gyro_x_sum += (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
        gyro_y_sum += (int16_t)(Rec_Data[2] << 8 | Rec_Data[3]);
        gyro_z_sum += (int16_t)(Rec_Data[4] << 8 | Rec_Data[5]);
        
        HAL_Delay(3); // Ch? m?t chút gi?a các l?n d?c
    }
    
    // Tính giá tr? trung bình và luu vào bi?n offset toàn c?c
    gyro_x_offset = gyro_x_sum / GYRO_CALIBRATION_SAMPLES;
    gyro_y_offset = gyro_y_sum / GYRO_CALIBRATION_SAMPLES;
    gyro_z_offset = gyro_z_sum / GYRO_CALIBRATION_SAMPLES;
}

void Calibrate_Magnetometer(uint32_t duration_ms)
{
    uint8_t i2c_buf[6];
    int16_t mag_raw[3]; // M?ng d? luu giá tr? thô [X, Y, Z]

    // Kh?i t?o các giá tr? min/max v?i giá tr? c?c doan
    // d? b?t k? giá tr? d?c d?u tiên nào cung s? ghi dè lên chúng.
    int16_t mag_max[3] = {-32767, -32767, -32767}; // [X_max, Y_max, Z_max]
    int16_t mag_min[3] = { 32767,  32767,  32767}; // [X_min, Y_min, Z_min]
    
    // L?y th?i di?m b?t d?u
    uint32_t start_time = HAL_GetTick();

    // Vòng l?p thu th?p d? li?u trong kho?ng th?i gian dã d?nh
    while (HAL_GetTick() - start_time < duration_ms)
    {
        // Ð?c 6 byte d? li?u t? k? t? thanh ghi DATA_OUT_X_MSB_REG
        if (HAL_I2C_Mem_Read(&hi2c2, HMC5883L_ADDR, DATA_OUT_X_MSB_REG, I2C_MEMADD_SIZE_8BIT, i2c_buf, 6, 100) == HAL_OK)
        {
            // Gán giá tr? thô vào m?ng, chú ý th? t? thanh ghi c?a HMC5883L là X, Z, Y
            mag_raw[0] = (int16_t)((i2c_buf[0] << 8) | i2c_buf[1]); // Tr?c X
            mag_raw[2] = (int16_t)((i2c_buf[2] << 8) | i2c_buf[3]); // Tr?c Z
            mag_raw[1] = (int16_t)((i2c_buf[4] << 8) | i2c_buf[5]); // Tr?c Y
            
            // Dùng vòng l?p d? c?p nh?t giá tr? min/max cho c? 3 tr?c
            for(int i = 0; i < 3; i++)
            {
                if (mag_raw[i] > mag_max[i]) {
                    mag_max[i] = mag_raw[i];
                }
                if (mag_raw[i] < mag_min[i]) {
                    mag_min[i] = mag_raw[i];
                }
            }
        }
        
        // Thêm m?t delay nh? d? không d?c quá nhanh và làm quá t?i bus I2C
        HAL_Delay(50); // T?n s? d?c kho?ng 20Hz là d? cho vi?c hi?u ch?nh
    }
    
    // === TÍNH TOÁN K?T QU? CU?I CÙNG ===
    // Khi vòng l?p k?t thúc, tính toán offset t? giá tr? min/max dã thu th?p
    // Công th?c: offset = (max_value + min_value) / 2
    mag_offset_x = (mag_max[0] + mag_min[0]) / 2;
    mag_offset_y = (mag_max[1] + mag_min[1]) / 2;
    mag_offset_z = (mag_max[2] + mag_min[2]) / 2;
    
    // K?t qu? dã du?c luu vào các bi?n toàn c?c mag_offset_x, mag_offset_y, mag_offset_z.
    // Bây gi? b?n có th? xem chúng qua Debugger ho?c in ra UART.
}
void MPU6050_Read_Data(MPU6050_Raw *Raw)
{
	uint8_t Rec_Data[14];
	
	HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, ACCEL_XOUT_H_REG, I2C_MEMADD_SIZE_8BIT, Rec_Data, 14, timeOut);

	Raw->Accel_X_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
	Raw->Accel_Y_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data[3]);
	Raw->Accel_Z_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data[5]);
	Raw->Temp        = (int16_t)(Rec_Data[6] << 8 | Rec_Data[7]);
	Raw->Gyro_X_RAW  = (int16_t)(Rec_Data[8] << 8 | Rec_Data[9]);
	Raw->Gyro_Y_RAW  = (int16_t)(Rec_Data[10] << 8 | Rec_Data[11]);
	Raw->Gyro_Z_RAW  = (int16_t)(Rec_Data[12] << 8 | Rec_Data[13]);

	Raw->Gyro_X_RAW -= gyro_x_offset;
  Raw->Gyro_Y_RAW -= gyro_y_offset;
  Raw->Gyro_Z_RAW -= gyro_z_offset;
	
	Raw->Ax = Raw->Accel_X_RAW / 8192.0;
	Raw->Ay = Raw->Accel_Y_RAW / 8192.0;
	Raw->Az = Raw->Accel_Z_RAW / 8192.0;

	Raw->Gx = Raw->Gyro_X_RAW / 131;
	Raw->Gy = Raw->Gyro_Y_RAW / 131;
	Raw->Gz = Raw->Gyro_Z_RAW / 131;

}

/*
void MPU6050_Read_Angle(MPU6050_Data *Angle)
{
	MPU6050_Raw Raw;
	MPU6050_Read_Data(&Raw);

	Angle->Pitch_Accel = -atan(Raw.Ax / (sqrt(pow(Raw.Ay, 2) + pow(Raw.Az, 2)))) * 180 / M_PI;
	Angle->Row_Accel   =  atan(Raw.Ay / (sqrt(pow(Raw.Ax, 2) + pow(Raw.Az, 2)))) * 180 / M_PI;

	dt = (double)(HAL_GetTick() - timer) / 1000.0;
	timer = HAL_GetTick();

	Angle->Pitch_Gyro += Raw.Gy * dt;
	Angle->Row_Gyro   += Raw.Gx * dt;
	Angle->Yaw_Gyro   += Raw.Gz * dt;

	Angle->Pitch = Angle->Pitch_Gyro * 0.95 + Angle->Pitch_Accel * 0.05;
	Angle->Row   = Angle->Row_Gyro * 0.95 + Angle->Row_Accel * 0.05;
	Angle->Yaw   = Angle->Yaw_Gyro;

	Angle->TempdegC = (float)((int16_t)Raw.Temp / 340.0 + 36.53);
}
*/
// ===================== HMC5883L Functions =====================
bool HMC5883L_Init(void)
{
    uint8_t Data;
    HAL_StatusTypeDef ret;

    HAL_Delay(50); // Allow sensor to power up

    // Write Configuration Register A
    Data = CONFIG_A_8AVG_15HZ;
    ret = HAL_I2C_Mem_Write(&hi2c2, HMC5883L_ADDR, CONFIG_A_REG, I2C_MEMADD_SIZE_8BIT, &Data, 1, HMC5883L_TIMEOUT);
    if (ret != HAL_OK) return false;
    HAL_Delay(6);

    // Write Configuration Register B
    Data = CONFIG_B_GAIN_1090;
    ret = HAL_I2C_Mem_Write(&hi2c2, HMC5883L_ADDR, CONFIG_B_REG, I2C_MEMADD_SIZE_8BIT, &Data, 1, HMC5883L_TIMEOUT);
    if (ret != HAL_OK) return false;
    HAL_Delay(1);

    // Write Mode Register
    Data = MODE_CONTINUOUS;
    ret = HAL_I2C_Mem_Write(&hi2c2, HMC5883L_ADDR, MODE_REG, I2C_MEMADD_SIZE_8BIT, &Data, 1, HMC5883L_TIMEOUT);
    if (ret != HAL_OK) return false;
    HAL_Delay(6);

    // Read Identification Register A
    ret = HAL_I2C_Mem_Read(&hi2c2, HMC5883L_ADDR, IDENT_A_REG, I2C_MEMADD_SIZE_8BIT, &Data, 1, HMC5883L_TIMEOUT);
    if (ret != HAL_OK || Data != 'H') return false;

    return true;
}

void HMC5883L_Read_Data(HMC5883L_Raw *Raw)
{
    uint8_t buf[6];
//		int16_t HMC5883L_offset_x = -43;
//		int16_t HMC5883L_offset_y = 105;
//		int16_t HMC5883L_offset_z = -195;
    if (HAL_I2C_Mem_Read(&hi2c2, HMC5883L_ADDR, DATA_OUT_X_MSB_REG, I2C_MEMADD_SIZE_8BIT, buf, 6, HMC5883L_TIMEOUT) != HAL_OK)
		{return ;}

    Raw->Mag_X_RAW = (int16_t)((buf[0] << 8) | buf[1]);
    Raw->Mag_Z_RAW = (int16_t)((buf[2] << 8) | buf[3]);
    Raw->Mag_Y_RAW = (int16_t)((buf[4] << 8) | buf[5]);

//		Raw->Mag_X_RAW -= HMC5883L_offset_x;
//		Raw->Mag_Y_RAW -= HMC5883L_offset_y;
//		Raw->Mag_Z_RAW -= HMC5883L_offset_z;
    
		// Chuy?n thành don v? milli-Gauss
    Raw->Mx = ((float)Raw->Mag_X_RAW - MAG_OFFSET_X) * 0.92f;
    Raw->My = ((float)Raw->Mag_Y_RAW - MAG_OFFSET_Y) * 0.92f;
    Raw->Mz = ((float)Raw->Mag_Z_RAW - MAG_OFFSET_Z) * 0.92f;
}
bool MPU6050_Bypass_Enable(void)
{
    HAL_StatusTypeDef ret;
    uint8_t data;

    // 1. Disable Sleep mode (PWR_MGMT_1, 0x6B -> 0x00)
    data = 0x00;
    ret = HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, 0x6B, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    if (ret != HAL_OK) return false;
    HAL_Delay(10);

    // 2. Disable I2C Master Mode (USER_CTRL, 0x6A -> 0x00)
    data = 0x00;
    ret = HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, 0x6A, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    if (ret != HAL_OK) return false;
    HAL_Delay(10);

    // 3. Enable BYPASS_EN (INT_PIN_CFG, 0x37 -> 0x02)
    data = 0x02;
    ret = HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, 0x37, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    if (ret != HAL_OK) return false;
    HAL_Delay(10);

    return true;
}
void MPU6050_HMC5883L_Init_All(void)
{
    MPU6050_Init();
    HAL_Delay(10);

    MPU6050_Bypass_Enable();
    HAL_Delay(10);

    HMC5883L_Init();
    HAL_Delay(10);
}

void MPU6050_HMC5883L_Read_All(MPU6050_Raw *mpu, HMC5883L_Raw *mag)
{
    MPU6050_Read_Data(mpu);
    HMC5883L_Read_Data(mag);
}

void PrepareDataForMadgwick(MPU6050_Raw *mpu, HMC5883L_Raw *mag,
														float *gx, float *gy, float *gz,
                            float *ax, float *ay, float *az,
                            float *mx, float *my, float *mz)
{
    *gx = mpu->Gx * DEG2RAD;
    *gy = mpu->Gy * DEG2RAD;
    *gz = mpu->Gz * DEG2RAD;

    *ax = mpu->Ax;
    *ay = mpu->Ay;
    *az = mpu->Az;

    *mx = mag->Mx * 0.001f; // t? milli-Gauss thành Gauss
    *my = mag->My * 0.001f;
    *mz = mag->Mz * 0.001f;
}