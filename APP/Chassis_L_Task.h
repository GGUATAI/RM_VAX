#ifndef  __CHASSIS_L_TASK_H
#define __CHASSIS_L_TASK_H

#include "main.h"
#include "cmsis_os.h"

#include "Chassis_Leg_Task.h"

extern float LQR_K_L[12];

extern uint8_t chassis_l_init_flag;

extern void Chassis_L_Init(void);
extern void Chassis_L_Task(void *argument);
extern void Chassis_L_Base_Init(chassis_leg_t *chassis, vmc_leg_t *vmc, pid_t *legl);
extern void Chassis_L_Feedback_Update(chassis_leg_t *chassis, vmc_leg_t *vmc, INS_t *ins);
extern void Chassis_L_Control_Loop(chassis_leg_t *chassis, vmc_leg_t *vmc_l, INS_t *ins, float *LQR_K, pid_t *leg);
extern void Left_Control(void);
#endif
