#ifndef __CHASSIS_R_TASK_H
#define __CHASSIS_R_TASK_H

#include "main.h"
#include "cmsis_os.h"

#include "Chassis_Leg_Task.h"

extern float LQR_K_R[12];

extern uint8_t chassis_r_init_flag;

extern void Chassis_R_Init(void);
extern void Chassis_R_Task(void *argument);
extern void Chassis_R_Base_Init(chassis_leg_t *chassis, vmc_leg_t *vmc, pid_t *legr);
extern void Chassis_R_Feedback_Update(chassis_leg_t *chassis, vmc_leg_t *vmc, INS_t *ins);
extern void Chassis_R_Control_Loop(chassis_leg_t *chassis, vmc_leg_t *vmc_r, INS_t *ins, float *LQR_K, pid_t *leg);
extern void Right_Control(void);
#endif
