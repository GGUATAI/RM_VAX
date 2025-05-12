#ifndef __CHASSIS_LEG_TASK_H
#define __CHASSIS_LEG_TASK_H

#include "main.h"
#include "cmsis_os.h"

#include "dm_motor.h"
#include "pid.h"
#include "VMC_calc.h"

typedef struct
{
    Joint_Motor_t joint_motor[6];
    Wheel_Motor_t wheel_motor[2];

    float v_set;    // 期望速度，单位是m/s
    float x_set;    // 期望位置，单位是m
    float turn_set; // 期望yaw轴弧度
    float roll_set; // 期望roll轴弧度
    float leg_set;  // 期望腿长，单位是m
    float last_leg_set;

    float v_filter; // 滤波后的车体速度，单位是m/s
    float x_filter; // 滤波后的车体位置，单位是m

    float pitch_r;
    float pitch_gyro_r;
    float pitch_l;
    float pitch_gyro_l;
    float roll;
    float total_yaw;
    float theta_err; // 两腿夹角误差

    float turn_T;  // yaw轴补偿
    float roll_f0; // roll轴补偿
    float leg_tp;  // 防劈叉补偿

    uint8_t start_flag;          // 启动标志
    uint8_t body_offground_flag; // 车体离地标志
    uint8_t leg_change_flag;     // 腿长改变标志

    uint8_t jump_flag;  // 跳跃标志
    uint8_t jump_flag2; // 跳跃标志

    uint8_t prejump_flag; // 预跳跃标志
    uint8_t recover_flag; // 一种情况下的倒地自起标志
} chassis_leg_t;

extern float Poly_Coefficient[12][4];

extern vmc_leg_t right;
extern vmc_leg_t left;
extern chassis_leg_t chassis_move;

extern pid_t LegL_Pid; // 左腿的腿长pd
extern pid_t LegR_Pid; // 右腿的腿长pd
extern pid_t Roll_Pid; // 横滚角补偿pd
extern pid_t Tp_Pid;   // 防劈叉补偿pd
extern pid_t Turn_Pid; // 转向pd

extern void Leg_Saturate(float *in, float min, float max);
extern void Leg_Pensation_Init(pid_t *roll, pid_t *Tp, pid_t *turn);

#endif
