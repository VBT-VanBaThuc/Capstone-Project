#ifndef KALMAN_H
#define KALMAN_H
typedef struct{
	float x;
	float P;
	float Q;
	float R;
	//float new_angle;
	float last_angle;
} Kalman_filter;


void kalman_init(Kalman_filter *kf, float x0, float Q, float R);
float kalman_update(Kalman_filter *kf, float z);
float deadband_filter(Kalman_filter *kf, float new_angle);
float kalman_deadband_filter(Kalman_filter *kf, float raw_angle) ;

#endif