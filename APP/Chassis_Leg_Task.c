#include "Chassis_Leg_Task.h"

float Poly_Coefficient[12][4] = {

		{-242.9620, 299.3549, -162.1772, -2.3617},
		{0.4096, 0.8223, -10.6855, 0.0679},
		{-30.0173, 32.5363, -12.5449, -3.1905},
		{-24.8376, 27.7830, -12.3033, -3.6670},
		{-75.2240, 103.2555, -57.4417, 16.9364},
		{-2.4809, 3.9657, -2.5241, 1.2559},
		{269.8904, -233.2223, 51.4253, 17.4715},
		{20.6657, -20.2606, 5.6966, 1.1458},
		{-56.8991, 80.9259, -44.2387, 10.6338},
		{-69.6440, 93.8583, -49.0809, 11.5144},
		{337.7607, -367.9950, 145.8889, 4.6029},
		{22.7427, -25.9250, 11.0196, -0.2817}

};

vmc_leg_t right;
vmc_leg_t left;
chassis_leg_t chassis_move;
pid_t LegL_Pid; // 左腿的腿长pd
pid_t LegR_Pid; // 右腿的腿长pd
pid_t Roll_Pid; // 横滚角补偿pd
pid_t Tp_Pid;   // 防劈叉补偿pd
pid_t Turn_Pid; // 转向pd

void Leg_Saturate(float *in, float min, float max)
{
    if (*in < min)
    {
        *in = min;
    }
    else if (*in > max)
    {
        *in = max;
    }
}

void Leg_Pensation_Init(pid_t *roll, pid_t *Tp, pid_t *turn)
{ // 补偿pid初始化：横滚角补偿、防劈叉补偿、偏航角补偿
	const static float roll_pid[3] = {ROLL_PID_KP, ROLL_PID_KI, ROLL_PID_KD};
	const static float tp_pid[3] = {TP_PID_KP, TP_PID_KI, TP_PID_KD};
	const static float turn_pid[3] = {TURN_PID_KP, TURN_PID_KI, TURN_PID_KD};

	PID_init(roll, PID_POSITION, roll_pid, ROLL_PID_MAX_OUT, ROLL_PID_MAX_IOUT);
	PID_init(Tp, PID_POSITION, tp_pid, TP_PID_MAX_OUT, TP_PID_MAX_IOUT);
	PID_init(turn, PID_POSITION, turn_pid, TURN_PID_MAX_OUT, TURN_PID_MAX_IOUT);
}
