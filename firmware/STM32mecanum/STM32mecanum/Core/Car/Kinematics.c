/*
 * Kinematics.c
 */

#include "Kinematics.h"

/**
 * @param cmd [vx,vy,omega],m/s & rad/s
 * @param motorRPM r/min
 */

void solveIK(float* cmd, float* motorRPM)
{
    float vx = cmd[0];           // m/s
    float vy = cmd[1];           // m/s
    float omega = cmd[2];        // rad/s

    float v_omega = omega * (RADIUS_X + RADIUS_Y); // m/s
/*
    motorRPM[0] = (vx - vy - v_omega) * MPS2RPM;
    motorRPM[1] = (vx + vy - v_omega) * MPS2RPM;
    motorRPM[2] = (vx - vy + v_omega) * MPS2RPM;
    motorRPM[3] = (vx + vy + v_omega) * MPS2RPM;
*/
    motorRPM[0] = (vx - vy - v_omega) * MPS2RPM;
    motorRPM[1] = (vx + vy + v_omega) * MPS2RPM;
    motorRPM[3] = (vx - vy + v_omega) * MPS2RPM;
    motorRPM[2] = (vx + vy - v_omega) * MPS2RPM;	
	}


void solveFK(float* motorRPM,float* carVel)
{
	carVel[0] = WHEEL_RADIUS*(motorRPM[0]+motorRPM[1]+motorRPM[3]+motorRPM[2])*RPM2RAD/4.0f;
	carVel[1] = WHEEL_RADIUS*(-motorRPM[0]+motorRPM[1]-motorRPM[3]+motorRPM[2])*RPM2RAD/4.0f;
	carVel[2] = WHEEL_RADIUS*(-motorRPM[0]+motorRPM[1]+motorRPM[3]-motorRPM[2])*RPM2RAD/(4.0f*(RADIUS_X+RADIUS_Y));
}
/*
void solveFK(float* motorRPM,float* carVel)
{
	carVel[0] = WHEEL_RADIUS*(motorRPM[0]+motorRPM[1]+motorRPM[2]+motorRPM[3])*RPM2RAD/4.0f;
	carVel[1] = WHEEL_RADIUS*(-motorRPM[0]+motorRPM[1]-motorRPM[2]+motorRPM[3])*RPM2RAD/4.0f;
	carVel[2] = WHEEL_RADIUS*(-motorRPM[0]-motorRPM[1]+motorRPM[2]+motorRPM[3])*RPM2RAD/(4.0f*(RADIUS_X+RADIUS_Y));
}
*/

void simpleControl(float* cmd)
{
	float motorRPM[4];
	solveIK(cmd,motorRPM);
	for (int i=0;i<4;i++)
	{
		float rpm = motorRPM[i];
		if (rpm > 120)
		{
			rpm = 120;
		}
		else if (rpm < -120)
		{
			rpm = -120;
		}
		float dutyCycle = rpm*8.0f/2000;
		if (i == 1|| i == 3)
		{
			dutyCycle *= -1;
		}
		CtrlMotor(i,dutyCycle);
	}
}

void PIDControl(float* target_rpms,float* motorFeedback,PIDStruct* pid)
{
//	float motorRPM[4];
//	solveIK(cmd,motorRPM);
	for (int i=0;i<4;i++)
	{
		pid[i].feedback = motorFeedback[i];
		pid[i].req = target_rpms[i];
		updatePID(&pid[i]);
		float dutyCycle = pid[i].u;
		if (i == 1|| i == 3)
		{
			dutyCycle *= -1;
		}
		//encoders[i].xr_phase -= motorRPM[i] / 60.0f / 200.0f * HALL_MAG_NUM * MOTOR_RATIO * 4;
		//dutyCycle = encoders[i].xr_phase * 0.0f;
		//if (i > 1)
		//{
		//	dutyCycle *= -1;
		//}
		//if(dutyCycle > 1.0) dutyCycle = 1.0;
		//if(dutyCycle < -1.0) dutyCycle = -1.0;
		//if(i == 3) dutyCycle = 1.0f;
		//dutyCycle = 0.5f;
		CtrlMotor(i,dutyCycle);
	}
}
