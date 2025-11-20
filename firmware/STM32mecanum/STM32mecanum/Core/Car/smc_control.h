#ifndef __SMC_CONTROL_H
#define __SMC_CONTROL_H

#define PI 3.14159265358979323846f

#define DISTANCE_THRESHOLD  0.01f // mét (2 cm)
#define ANGLE_THRESHOLD     0.025f // radian (~3 d?)

#define MAX_LINEAR_VEL      0.2f  // m/s
#define MAX_ANGULAR_VEL     0.5f  // rad/s
#define MAX_MOTOR_RPM       70.0f

// Khai báo c?u trúc d? li?u v? trí và v?n t?c
typedef struct {
    float x;
    float y;
    float theta;
} Position_t;

typedef struct {
    float vx;
    float vy;
    float omega;
} Velocity_t;

extern Position_t robot_current;
extern Position_t robot_target;
extern Velocity_t robot_measured;
extern Velocity_t robot_command;

extern float pos_x;
extern float pos_y;
extern float pos_theta;

// Prototype hàm di?u khi?n tru?t
void SMC_Controller(Position_t current, Position_t target, Velocity_t* cmd_vel);
void Limit_Wheel_Speeds(float* target_rpms, float* limited_rpms);

#endif
