#ifndef SIMPLE_KALMAN_FILTER_H
#define SIMPLE_KALMAN_FILTER_H

#include <stdint.h>

typedef struct {
    float err_measure;
    float err_estimate;
    float q;
    float kalman_gain;
    float current_estimate;
    float last_estimate;
} SimpleKalmanFilter_t;

void Kalman_Init(SimpleKalmanFilter_t *kf, float mea_e, float est_e, float q);
float Kalman_Update(SimpleKalmanFilter_t *kf, float measurement);
void Kalman_SetMeasurementError(SimpleKalmanFilter_t *kf, float mea_e);
void Kalman_SetEstimateError(SimpleKalmanFilter_t *kf, float est_e);
void Kalman_SetProcessNoise(SimpleKalmanFilter_t *kf, float q);
float Kalman_GetKalmanGain(SimpleKalmanFilter_t *kf);
float Kalman_GetEstimateError(SimpleKalmanFilter_t *kf);

#endif
