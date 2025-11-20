// smc_control.c
#include "smc_control.h"
#include "stm32f1xx_it.h"
#include "encoder.h"
#include "Kinematics.h"
#include "Motor.h"
#include <math.h>

// Thông s? di?u khi?n tru?t
#define k_x      0.43f 			//tang k-> nhanh,overshoot; giam k ->muot, on dinh
#define k_y      0.96f 			//0.7 1.63 0.75
#define k_theta  0.435f

#define PHI_POS    0.05f   // L?p biên cho sai s? v? trí (eRx, eRy)
#define PHI_THETA  0.05f   // L?p biên cho sai s? góc (e_theta)
#define PI 				 3.14159265358979323846f

extern Encoder encoders[4];
extern float yaw_corrected;
extern PIDStruct pid[4];

// Bi?n luu v? trí
float pos_x = 0.0f;
float pos_y = 0.0f;
float pos_theta = 0.0f;

// Khai báo tr?ng thái cho b? di?u khi?n tru?t
Position_t robot_current = {0.0f, 0.0f, 0.0f};
Position_t robot_target  = {1.0f, -0.5f, 0.0f};
Velocity_t robot_measured;
Velocity_t robot_command;

// Hàm chu?n hóa góc v? kho?ng [-pi, pi]
static float NormalizeAngle(float angle)
{
    float a = fmodf(angle + PI, 2.0f * PI);
    if (a < 0.0f) {
        a += 2.0f * PI;
    }
    return a - PI;
}


// Hàm bão hòa tránh chattering
static float Saturation(float s, float eps)
{
    if (s > eps) return 1.0f;
    else if (s < -eps) return -1.0f;
    else return s / eps;
}


static float Clamp(float value, float min, float max)
{
    if (value > max) return max;
    if (value < min) return min;
    return value;
}


void Limit_Wheel_Speeds(float* target_rpms, float* limited_rpms)
{
    // Tìm t?c d? (giá tr? tuy?t d?i) l?n nh?t
    float max_abs_speed = 0.0f;
    for (int i = 0; i < 4; i++) {
        float speed_abs = fabsf(target_rpms[i]);
        if (speed_abs > max_abs_speed) {
            max_abs_speed = speed_abs;
        }
    }

    // Tính toán t? l? thu nh? n?u c?n
    float scale_factor = 1.0f;
    if (max_abs_speed > MAX_MOTOR_RPM) {
        scale_factor = MAX_MOTOR_RPM / max_abs_speed;
    }

    // Áp d?ng t? l? cho t?t c? các bánh
    for (int i = 0; i < 4; i++) {
        limited_rpms[i] = target_rpms[i] * scale_factor;
    }
}


void SMC_Controller(Position_t current, Position_t target, Velocity_t* cmd_vel)
{
    float vx_cmd, vy_cmd, omega_cmd;

		float e_x_global = target.x - current.x;
    float e_y_global = target.y - current.y;
	  float dist_error = sqrtf(e_x_global * e_x_global + e_y_global * e_y_global);

    float path_orientation_target = 0.0f;
    float e_theta = NormalizeAngle(path_orientation_target - current.theta);

    // =========================================================================
    // PHÂN CHIA 2 GIAI ÐO?N HO?T Ð?NG C?A ROBOT
    // =========================================================================

    if (dist_error >= DISTANCE_THRESHOLD)
    {
        // === GIAI ÐO?N 1: DI CHUY?N (KHI CÒN XA ÐÍCH) ===

        // --- Chuy?n sai s? v? trí v? h? t?a d? robot ---
        float cos_theta = cosf(current.theta);
        float sin_theta = sinf(current.theta);
        float eRx = cos_theta * e_x_global + sin_theta * e_y_global;
        float eRy = -sin_theta * e_x_global + cos_theta * e_y_global;

        // --- Tính toán v?n t?c ---
        // Áp d?ng "vùng ch?t" cho di?u khi?n góc
        if (fabsf(e_theta) < ANGLE_THRESHOLD) {
            omega_cmd = 0.0f;
        } else {
            omega_cmd = k_theta * Saturation(e_theta, PHI_THETA);
        }
        
        // Tính toán v?n t?c dài
         vx_cmd = k_x * Saturation(eRx, PHI_POS);
         vy_cmd = k_y * Saturation(eRy, PHI_POS);

        // --- Gán giá tr? cu?i cùng cho giai do?n di chuy?n ---

		}
    else
    {
        // === GIAI ÐO?N 2: D?NG & TINH CH?NH (KHI ÐÃ Ð?N G?N ÐÍCH) ===
        // M?c tiêu: D?ng di chuy?n, ch? tinh ch?nh l?i góc l?n cu?i.
        
        vx_cmd  = 0.0f; // Ép d?ng di chuy?n
        vy_cmd  = 0.0f; // Ép d?ng di chuy?n

        // Logic di?u khi?n góc v?n gi? nguyên
        if (fabsf(e_theta) < ANGLE_THRESHOLD) {
            omega_cmd = 0.0f; // D?ng h?n khi góc dã chu?n
        } else {
            omega_cmd = k_theta * Saturation(e_theta, PHI_THETA);
        }

    }
		    cmd_vel->vx = vx_cmd;
        cmd_vel->vy = vy_cmd;
        cmd_vel->omega = omega_cmd;
}


