#include "simple_kalman_filter.h"
#include <math.h>

void Kalman_Init(SimpleKalmanFilter_t *kf, float mea_e, float est_e, float q)
{
    kf->err_measure = mea_e;
    kf->err_estimate = est_e;
    kf->q = q;

    kf->kalman_gain = 0.0f;
    kf->current_estimate = 0.0f;
    kf->last_estimate = 0.0f;
}

float Kalman_Update(SimpleKalmanFilter_t *kf, float measurement)
{
    kf->kalman_gain = kf->err_estimate / (kf->err_estimate + kf->err_measure);
    kf->current_estimate = kf->last_estimate + kf->kalman_gain * (measurement - kf->last_estimate);
    kf->err_estimate = (1.0f - kf->kalman_gain) * kf->err_estimate + fabsf(kf->last_estimate - kf->current_estimate) * kf->q;
    kf->last_estimate = kf->current_estimate;

    return kf->current_estimate;
}

void Kalman_SetMeasurementError(SimpleKalmanFilter_t *kf, float mea_e)
{
    kf->err_measure = mea_e;
}

void Kalman_SetEstimateError(SimpleKalmanFilter_t *kf, float est_e)
{
    kf->err_estimate = est_e;
}

void Kalman_SetProcessNoise(SimpleKalmanFilter_t *kf, float q)
{
    kf->q = q;
}

float Kalman_GetKalmanGain(SimpleKalmanFilter_t *kf)
{
    return kf->kalman_gain;
}

float Kalman_GetEstimateError(SimpleKalmanFilter_t *kf)
{
    return kf->err_estimate;
}
