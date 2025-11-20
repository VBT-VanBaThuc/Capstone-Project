/*
 * Kinematics.h
 */

#ifndef CAR_KINEMATICS_H_
#define CAR_KINEMATICS_H_

#include "math.h"
#include "encoder.h"
#include "Motor.h"
#include "control.h"
#include "smc_control.h"

#define WHEEL_RADIUS 0.0485  // M
#define RADIUS_X 0.199//0.256

#define RADIUS_Y 0.256//0.197
//#define RPM2RAD 0.1046667
#define RAD2RPM 9.554
//#define RPM2MPS (2.0f * PI * WHEEL_RADIUS / 60.0f)  // m/s
#define MPS2RPM (60.0f / (2.0f * PI * WHEEL_RADIUS)) // chuy?n t? m/s ? rpm
#define RPM2MPS (2.0f * PI * WHEEL_RADIUS / 60.0f)
#define RPM2RAD (2.0f * PI / 60.0f)

#define MAX_VELOCITY 1.5
#define MAX_OMEGA 0.2
void solveIK(float* cmd,float* motorRPM);
void solveFK(float* motorRPM,float* carVel);

void simpleControl(float* cmd);
void PIDControl(float* cmd,float* motorFeedback,PIDStruct* pid);
#endif /* CAR_KINEMATICS_H_ */
