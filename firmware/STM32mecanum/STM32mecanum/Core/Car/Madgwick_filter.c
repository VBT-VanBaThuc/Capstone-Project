#include "madgwick_filter.h"

// ===================== Bien toan cuc ======================
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
float beta = 0.0f; //0.1f; 

// ===================== Ham xu ly chinh ======================
void MadgwickAHRSupdate(float gx, float gy, float gz,
                        float ax, float ay, float az,
                        float mx, float my, float mz)
{
    float recipNorm;
    float s0, s1, s2, s3;
    float qDot1, qDot2, qDot3, qDot4;
    float hx, hy;
    float _2q0mx, _2q0my, _2q0mz;
    float _2q1mx;
    float _2q0 = 2.0f * q0;
    float _2q1 = 2.0f * q1;
    float _2q2 = 2.0f * q2;
    float _2q3 = 2.0f * q3;
    float _2q0q2 = 2.0f * q0 * q2;
    float _2q2q3 = 2.0f * q2 * q3;
    float q0q0 = q0 * q0;
    float q0q1 = q0 * q1;
    float q0q2 = q0 * q2;
    float q0q3 = q0 * q3;
    float q1q1 = q1 * q1;
    float q1q2 = q1 * q2;
    float q1q3 = q1 * q3;
    float q2q2 = q2 * q2;
    float q2q3 = q2 * q3;
    float q3q3 = q3 * q3;

    // Dam bao co du lieu hop le
    if ((ax == 0.0f && ay == 0.0f && az == 0.0f) || 
        (mx == 0.0f && my == 0.0f && mz == 0.0f)) {
        return;
    }

    // Chuan hoa Accel
    recipNorm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    // Chuan hoa Magnetometer
    recipNorm = invSqrt(mx * mx + my * my + mz * mz);
    mx *= recipNorm;
    my *= recipNorm;
    mz *= recipNorm;

    // Tinh gia tri tu truong tham chieu
    _2q0mx = 2.0f * q0 * mx;
    _2q0my = 2.0f * q0 * my;
    _2q0mz = 2.0f * q0 * mz;
    _2q1mx = 2.0f * q1 * mx;
    hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 +
         _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
    hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 -
         my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;

    float _2bx = sqrtf(hx * hx + hy * hy);
    float _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + 
                 _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 - 
                 mz * q2q2 + mz * q3q3;

    float _4bx = 2.0f * _2bx;
    float _4bz = 2.0f * _2bz;

    // Gradient descent algorithm corrective step
    s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax) +
         _2q1 * (2.0f * q0q1 + _2q2q3 - ay) -
         _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + 
         _2bz * (q1q3 - q0q2) - mx) +
         (-_2bx * q3 + _2bz * q1) *
         (_2bx * (q1q2 - q0q3) + 
         _2bz * (q0q1 + q2q3) - my) +
         _2bx * q2 *
         (_2bx * (q0q2 + q1q3) + 
         _2bz * (0.5f - q1q1 - q2q2) - mz);
    s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax) +
         _2q0 * (2.0f * q0q1 + _2q2q3 - ay) -
         4.0f * q1 *
         (1 - 2.0f * q1q1 - 2.0f * q2q2 - az) +
         _2bz * q3 *
         (_2bx * (0.5f - q2q2 - q3q3) + 
         _2bz * (q1q3 - q0q2) - mx) +
         (_2bx * q2 + _2bz * q0) *
         (_2bx * (q1q2 - q0q3) + 
         _2bz * (q0q1 + q2q3) - my) +
         (_2bx * q3 - _4bz * q1) *
         (_2bx * (q0q2 + q1q3) + 
         _2bz * (0.5f - q1q1 - q2q2) - mz);
    s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax) +
         _2q3 * (2.0f * q0q1 + _2q2q3 - ay) -
         4.0f * q2 *
         (1 - 2.0f * q1q1 - 2.0f * q2q2 - az) +
         (-_4bx * q2 - _2bz * q0) *
         (_2bx * (0.5f - q2q2 - q3q3) + 
         _2bz * (q1q3 - q0q2) - mx) +
         (_2bx * q1 + _2bz * q3) *
         (_2bx * (q1q2 - q0q3) + 
         _2bz * (q0q1 + q2q3) - my) +
         (_2bx * q0 - _4bz * q2) *
         (_2bx * (q0q2 + q1q3) + 
         _2bz * (0.5f - q1q1 - q2q2) - mz);
    s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax) +
         _2q2 * (2.0f * q0q1 + _2q2q3 - ay) +
         (-_4bx * q3 + _2bz * q1) *
         (_2bx * (0.5f - q2q2 - q3q3) + 
         _2bz * (q1q3 - q0q2) - mx) +
         (-_2bx * q0 + _2bz * q2) *
         (_2bx * (q1q2 - q0q3) + 
         _2bz * (q0q1 + q2q3) - my) +
         _2bx * q1 *
         (_2bx * (q0q2 + q1q3) + 
         _2bz * (0.5f - q1q1 - q2q2) - mz);

    recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    s0 *= recipNorm;
    s1 *= recipNorm;
    s2 *= recipNorm;
    s3 *= recipNorm;

    // Update quaternion theo t?c d? quay + correction
    qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz) - beta * s0;
    qDot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy) - beta * s1;
    qDot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx) - beta * s2;
    qDot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx) - beta * s3;

    // Tich phan cap nhat quaternion
    q0 += qDot1* (1.0f / sampleFreq);
    q1 += qDot2* (1.0f / sampleFreq);
    q2 += qDot3* (1.0f / sampleFreq);
    q3 += qDot4* (1.0f / sampleFreq);

    // Chuan hoa quaternion
    recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= recipNorm;
    q1 *= recipNorm;
    q2 *= recipNorm;
    q3 *= recipNorm;
}

// ===================== IMU Only (không tu ke) ======================
void MadgwickAHRSupdateIMU(float gx, float gy, float gz,
                           float ax, float ay, float az)
{
	
}

// ===================== Lay Euler angle ======================
void GetOrientation(float* pitch, float* roll, float* yaw)
{
    *pitch = asinf(2.0f * (q0 * q2 - q1 * q3)) * RAD2DEG;
    *roll  = atan2f(2.0f * (q0 * q1 + q2 * q3),
                    1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD2DEG;
    *yaw   = atan2f(2.0f * (q0 * q3 + q1 * q2),
                    1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD2DEG;
}

// Fast inverse square-root
float invSqrt(float x) {
	float halfx = 0.5f * x;
	float y = x;
	long i = *(long*)&y;
	i = 0x5f3759df - (i>>1);
	y = *(float*)&i;
	y = y * (1.5f - (halfx * y * y));
	return y;
}