#include "kalman.h"
#include "math.h"

void kalman_init(Kalman_filter *kf, float x0, float Q, float R){
	kf->x = x0;
	kf->P = 1.0f;
	kf->Q = Q;
	kf->R = R;
	//kf->new_angle = 1.0f;
	kf->last_angle = 1.0f;

}


float kalman_update(Kalman_filter *kf, float z) {
    // D? doán
    kf->P = kf->P + kf->Q;

    // Tính h? s? Kalman
    float K = kf->P / (kf->P + kf->R);

    // C?p nh?t giá tr? u?c lu?ng
    kf->x = kf->x + K * (z - kf->x);

    // C?p nh?t sai s?
    kf->P = (1 - K) * kf->P;

    return kf->x;
}

float deadband = 0.45f;  // Ngu?ng góc t?i thi?u d? c?p nh?t

float deadband_filter(Kalman_filter *kf, float new_angle) {
    if (fabs(new_angle - kf->last_angle) > deadband) {
        kf->last_angle = new_angle;
    }
    return kf->last_angle;
}

float kalman_deadband_filter(Kalman_filter *kf, float raw_angle) {
    float filtered_deadband = deadband_filter(kf, raw_angle);
    return kalman_update(kf, filtered_deadband);
}