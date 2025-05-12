#ifndef __OBSERVE_TASK_H
#define __OBSERVE_TASK_H

#include "main.h"
#include "cmsis_os.h"

#include "VMC_Calc.h"
#include "Kalman_filter.h"

extern void Observe_Init(void);
extern void Observe_Task(void *argument);
extern void xvEstimateKF_Init(KalmanFilter_t *EstimateKF);
extern void xvEstimateKF_Update(KalmanFilter_t *EstimateKF, float acc, float vel);

#endif
