/**
  *********************************************************************
  * @file      chassisR_task.c/h
  * @brief     该任务控制右半部分的电机，分别是两个DM4310和一个DM6215，这三个电机挂载在can1总线上
    *						 从底盘上往下看，右上角的DM4310发送id为6、接收id为3，
    *						 右下角的DM4310发送id为8、接收id为4，
    *						 右边DM轮毂电机发送id为1、接收id为0。
  * @note
  * @history
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  *********************************************************************
  */

#include "Chassis_R_Task.h"

#include "INS_Task.h"
#include "Observe_Task.h"

#include "bsp_can.h"

#include "pid.h"
#include "VMC_calc.h"

osThreadId_t chassis_r_task_handel;

float LQR_K_R[12] = PARA;

void Chassis_R_Init( void )
{
	osThreadAttr_t attr = {
			.name = "Chassis_R_Task",
			.stack_size = 128 * 8,
			.priority = ( osPriority_t )osPriorityRealtime7, };
	chassis_r_task_handel = osThreadNew( Chassis_R_Task, NULL, &attr );
}

uint32_t chassis_r_diff;
uint8_t chassis_r_init_flag;

void Chassis_R_Task( void *argument )
{
	while( INS.ins_flag == 0 )
	{ // 等待加速度收敛
		osDelay( 1 );
	}
	
	Chassis_R_Base_Init( &chassis_move, &right, &LegR_Pid ); // 初始化右边两个关节电机和右边轮毂电机的id和控制模式、初始化腿部
	chassis_r_init_flag = 1;
	
	uint32_t time = osKernelGetTickCount( );
	while( 1 )
	{
		//		Chassis_R_Feedback_Update (&chassis_move, &right, &INS);//更新数据
		//
		//		Chassis_R_Control_Loop (&chassis_move, &right, &INS, LQR_K_R, &LegR_Pid);//控制计算
		Right_Control( );

		chassis_r_diff = osKernelGetTickCount( ) - time;
		time = osKernelGetTickCount( );
		osDelayUntil( time + CHASSIS_R_TASK_PERIOD );
	}
}

void Chassis_R_Base_Init( chassis_leg_t *chassis, vmc_leg_t *vmc, pid_t *legr )
{
	const static float legr_pid[3] = { LEG_PID_KP, LEG_PID_KI, LEG_PID_KD };

	joint_motor_init( &chassis->joint_motor[0], 0, MIT_MODE ); // 发送id为0
	joint_motor_init( &chassis->joint_motor[1], 1, MIT_MODE ); // 发送id为1

	save_pos_zero( &hfdcan1, chassis->joint_motor[0].para.id, MIT_MODE );
	save_pos_zero( &hfdcan1, chassis->joint_motor[1].para.id, MIT_MODE );

	VMC_Init( vmc ); // 给杆长赋值

	PID_init( legr, PID_POSITION, legr_pid, LEG_PID_MAX_OUT, LEG_PID_MAX_IOUT ); // 腿长pid

	for( int j = 0; j < 10; j++ )
	{
		enable_motor_mode( &hfdcan1, chassis->joint_motor[0].para.id, chassis->joint_motor[0].mode );
	}
	osDelay(200);
	for( int j = 0; j < 10; j++ )
	{
		enable_motor_mode( &hfdcan1, chassis->joint_motor[1].para.id, chassis->joint_motor[1].mode );
	}
	osDelay(200);
}

void Chassis_R_Feedback_Update( chassis_leg_t *chassis, vmc_leg_t *vmc, INS_t *ins )
{
	right.phi1 = pi / 2.0f + chassis_move.joint_motor[0].para.pos + 1.88106048f;
	right.phi4 = pi / 2.0f + chassis_move.joint_motor[1].para.pos - 1.88106048f;

	chassis->pitch_r = ins->Pitch;
	chassis->pitch_gyro_r = ins->Gyro[0];

	chassis->total_yaw = ins->YawTotalAngle;
	chassis->roll = ins->Roll;
	chassis->theta_err = 0.0f - ( vmc->theta + left.theta );

	//	if (ins -> Pitch<(3.1415926f / 6.0f) && ins -> Pitch> (-3.1415926f / 6.0f)) {//根据pitch角度判断倒地自起是否完成
	//		chassis -> recover_flag = 0;
	//}
}

uint8_t right_flag = 0;
extern uint8_t left_flag;

void Chassis_R_Control_Loop( chassis_leg_t *chassis, vmc_leg_t *vmc_r, INS_t *ins, float *LQR_K, pid_t *leg )
{
	static float err[6] = { 0.0f };
	VMC_Calc_Base_Data_Right( vmc_r, ins,
							  ( ( float )CHASSIS_R_TIME ) * 3.0f /
							  1000.0f ); // 计算theta和d_theta给lqr用，同时也计算右腿长L0,该任务控制周期是3*0.001秒

	for( int i = 0; i < 12; i++ )
	{
		//		LQR_K[i] = LQR_K_Calc (&Poly_Coefficient[i][0], vmc_r -> L0);
		LQR_K[i] = LQR_K_R[i];
	}

	// chassis->turn_T=PID_Calc(&Turn_Pid, chassis->total_yaw, chassis->turn_set);//yaw轴pid计算
	chassis->turn_T =
			Turn_Pid.Kp * ( chassis->turn_set - chassis->total_yaw ) - Turn_Pid.Kd * ins->Gyro[2]; // 这样计算更稳一点
	// chassis->roll_f0=PID_Calc(&Roll_Pid, chassis->roll,chassis->roll_set);//roll轴pid计算
	chassis->roll_f0 = Roll_Pid.Kp * ( chassis->roll_set - chassis->roll ) - Roll_Pid.Kd * ins->Gyro[1];
	chassis->leg_tp = PID_Calc( &Tp_Pid, chassis->theta_err, 0.0f ); // 防劈叉pid计算

	err[0] = vmc_r->theta - 0.0f;
	err[1] = vmc_r->d_theta - 0.0f;
	err[2] = chassis->x_filter - chassis->x_set;
	//	err[2] = 0.0f;
	err[3] = chassis->v_filter - chassis->v_set;
	err[4] = chassis->pitch_r - 0.0f;
	err[5] = chassis->pitch_gyro_r - 0.0f;
	chassis->wheel_motor[0].wheel_T = ( LQR_K[0] * err[0] + LQR_K[1] * err[1] + LQR_K[2] * err[2] +
										LQR_K[3] * err[3] + LQR_K[4] * err[4] + LQR_K[5] * err[5] );
	vmc_r->Tp = ( LQR_K[6] * err[0] + LQR_K[7] * err[1] + LQR_K[8] * err[2] + LQR_K[9] * err[3] + LQR_K[10] * err[4] +
				  LQR_K[11] * err[5] );

	//	data_view[2] = vmc_r -> theta;
	//	data_view[3] = vmc_r -> d_theta;
	//	chassis -> wheel_motor[0] . wheel_T = chassis -> wheel_motor[0] . wheel_T - chassis -> turn_T;    //轮毂电机输出力矩
	Leg_Saturate( &chassis->wheel_motor[0].wheel_T, -1.0f * MAX_TORQUE_DJI3508, MAX_TORQUE_DJI3508 );

	//	vmc_r -> Tp = vmc_r -> Tp + chassis -> leg_tp;//髋关节输出力矩

	vmc_r->F0 = MG / arm_cos_f32( vmc_r->theta ) + PID_Calc( leg, vmc_r->L0, chassis->leg_set ); // 前馈+pd

	right_flag = Ground_Detection_R( vmc_r, ins ); // 右腿离地检测

	if( chassis->recover_flag == 0 )
	{ // 倒地自起不需要检测是否离地
		if( right_flag == 1 && left_flag == 1 && vmc_r->leg_flag == 0 )
		{ // 当两腿同时离地并且遥控器没有在控制腿的伸缩时，才认为离地
			chassis->wheel_motor[0].wheel_T = 0.0f;
			vmc_r->Tp = LQR_K[6] * ( vmc_r->theta - 0.0f ) + LQR_K[7] * ( vmc_r->d_theta - 0.0f );

			chassis->x_filter = 0.0f;
			chassis->x_set = chassis->x_filter;
			chassis->turn_set = chassis->total_yaw;
			vmc_r->Tp = vmc_r->Tp + chassis->leg_tp;
		}
		else
		{                       // 没有离地
			vmc_r->leg_flag = 0; // 置为0

			vmc_r->F0 = vmc_r->F0 - chassis->roll_f0; // roll轴补偿取反然后加上去
		}
	}
	else if( chassis->recover_flag == 1 )
	{
		vmc_r->Tp = 0.0f;
	}

	Leg_Saturate( &vmc_r->F0, -1.0f * MAX_F0, MAX_F0 ); // 限幅

	VMC_Calc_T_Joint( vmc_r ); // 计算期望的关节输出力矩

	// 额定扭矩
	Leg_Saturate( &vmc_r->torque_set[1], -1.0f * MAX_TORQUE_DM4310, MAX_TORQUE_DM4310 );
	Leg_Saturate( &vmc_r->torque_set[0], -1.0f * MAX_TORQUE_DM4310, MAX_TORQUE_DM4310 );
}

void Right_Control( void )
{
	static float err[6] = { 0.0f };
	static uint32_t right_dwt = 0;
	static float dt = 0;

	right.phi1 = pi / 2.0f + chassis_move.joint_motor[0].para.pos + 1.88106048f;
	right.phi4 = pi / 2.0f + chassis_move.joint_motor[1].para.pos - 1.88106048f;

	right.pitch = INS.Pitch;
	right.d_pitch = INS.Gyro[0];

	chassis_move.total_yaw = INS.YawTotalAngle;
	chassis_move.roll = INS.Roll;
	chassis_move.theta_err = 0.0f - ( right.theta + left.theta );

	if( right.pitch > 0.36f || right.pitch < -0.36f )
	{
		chassis_move.recover_flag = 1;
	}
	else
	{
		chassis_move.recover_flag = 0;
	}

	right.YD = right.l4 * arm_sin_f32( right.phi4 );
	right.YB = right.l1 * arm_sin_f32( right.phi1 );
	right.XD = right.l5 + right.l4 * arm_cos_f32( right.phi4 );
	right.XB = right.l1 * arm_cos_f32( right.phi1 );

	right.l_BD = sqrt(
			( right.XD - right.XB ) * ( right.XD - right.XB ) +
			( right.YD - right.YB ) * ( right.YD - right.YB ) );

	right.A0 = 2 * right.l2 * ( right.XD - right.XB );
	right.B0 = 2 * right.l2 * ( right.YD - right.YB );
	right.C0 = right.l2 * right.l2 + right.l_BD * right.l_BD - right.l3 * right.l3;
	right.phi2 = 2 *
				 atan2f( ( right.B0 +
						   sqrt( right.A0 * right.A0 + right.B0 * right.B0 - right.C0 * right.C0 ) ),
						 right.A0 + right.C0 );
	right.phi3 = atan2f( right.YB - right.YD + right.l2 * arm_sin_f32( right.phi2 ),
						 right.XB - right.XD + right.l2 * arm_cos_f32( right.phi2 ) );

	right.XC = right.l1 * arm_cos_f32( right.phi1 ) + right.l2 * arm_cos_f32( right.phi2 );
	right.YC = right.l1 * arm_sin_f32( right.phi1 ) + right.l2 * arm_sin_f32( right.phi2 );

	//	right . L0 = sqrt ((right . XC - right . l5 / 2.0f) * (right . XC - right . l5 / 2.0f) + right . YC * right . YC);
	//	right . phi0 = atan2f (right . YC, (right . XC - right . l5 / 2.0f));
	//////////////////////////////////////////更改重心///////////////////////////////////////////////////////
	right.L0 = sqrt( ( right.XC - right.l5 / 2.0f ) * ( right.XC - right.l5 / 2.0f ) + right.YC * right.YC );
	right.phi0 = atan2f( right.YC, ( right.XC - right.l5 / 2.0f ) );
	//////////////////////////////////////////////////////////////////////////////////////////////////////

	right.alpha = pi / 2.0f - right.phi0;
	if( dt == 0 )
	{
		right.last_phi0 = right.phi0;
	}
	dt = DWT_GetDeltaT( &right_dwt );

	right.d_phi0 = ( right.phi0 - right.last_phi0 ) / dt;

	right.d_alpha = 0.0f - left.d_phi0;

	right.theta = pi / 2.0f - right.pitch - right.phi0;
	right.d_theta = -right.d_pitch - right.d_phi0;

	right.last_phi0 = right.phi0;

	right.d_L0 = ( right.L0 - right.last_L0 ) / dt;
	right.dd_L0 = ( right.d_L0 - right.last_d_L0 ) / dt;

	right.last_d_L0 = right.d_L0;
	right.last_L0 = right.L0;

	right.dd_theta = ( right.d_theta - right.last_d_theta ) / dt;
	right.last_d_theta = right.d_theta;

	right.v = -chassis_move.v_filter;
	right.x = -chassis_move.x_filter;

	right.v_tar = -chassis_move.v_set;
	right.x_tar = -chassis_move.x_set;

	chassis_move.turn_T = Turn_Pid.Kp * ( chassis_move.turn_set - chassis_move.total_yaw ) -
						  Turn_Pid.Kd * INS.Gyro[2]; // 这样计算更稳一点
	Leg_Saturate( &chassis_move.turn_T, -1.0f * TURN_PID_MAX_OUT, TURN_PID_MAX_OUT );
	chassis_move.roll_f0 =
			Roll_Pid.Kp * ( chassis_move.roll_set - chassis_move.roll ) - Roll_Pid.Kd * INS.Gyro[1];
	Leg_Saturate( &chassis_move.roll_f0, -1.0f * ROLL_PID_MAX_OUT, ROLL_PID_MAX_OUT );
	chassis_move.leg_tp = PID_Calc( &Tp_Pid, chassis_move.theta_err, 0.0f ); // 防劈叉pid计算
	Leg_Saturate( &chassis_move.leg_tp, -1.0f * TP_PID_MAX_OUT, TP_PID_MAX_OUT );

	for( int i = 0; i < 12; i++ )
	{
		LQR_K_R[i] = LQR_K_Calc( &Poly_Coefficient[i][0], right.L0 );
	}

	err[0] = 0.0f - right.theta;
	err[1] = 0.0f - right.d_theta;
	err[2] = right.x_tar - right.x;
	err[3] = right.v_tar - right.v;
	err[4] = 0.0f - right.pitch;
	err[5] = 0.0f - right.d_pitch;

	chassis_move.wheel_motor[0].wheel_T = 0.0f;
	for( int i = 0; i < 6; i++ )
	{
		chassis_move.wheel_motor[0].wheel_T += LQR_K_R[i] * err[i];
		data_view[i] = err[i];
	}
	// 转向环
	chassis_move.wheel_motor[0].wheel_T += chassis_move.turn_T;
	data_view[6] = chassis_move.wheel_motor[0].wheel_T;

	right.Tp = 0.0f;
	for( int i = 6; i < 12; i++ )
	{
		right.Tp -= LQR_K_R[i] * err[i - 6];
		//		data_view[i+1] =  err[i-6];
	}
	// 防劈腿
	//	right . Tp += chassis_move . leg_tp;
	//	data_view[13] = right . Tp;
	//
	// 支持力
	right.F0 = MG / arm_cos_f32( right.theta ) + PID_Calc( &LegR_Pid, right.L0, chassis_move.leg_set );

	// 反解支持力
	//	right . F_N = right . F0 * arm_cos_f32 (right . theta) +
	//	             right . Tp * arm_sin_f32 (right . theta) / right . L0; // 腿部机构的力+轮子重力，这里忽略了轮子质量*驱动轮竖直方向运动加速度
	//	vmc->F_N=vmc->F0*arm_cos_f32(vmc->theta)+vmc->Tp*arm_sin_f32(vmc->theta)/vmc->L0
	//+0.6f*(ins->MotionAccel_n[2]-vmc->dd_L0*arm_cos_f32(vmc->theta)+2.0f*vmc->d_L0*vmc->d_theta*arm_sin_f32(vmc->theta)+vmc->L0*vmc->dd_theta*arm_sin_f32(vmc->theta)+vmc->L0*vmc->d_theta*vmc->d_theta*arm_cos_f32(vmc->theta));
	right.F_N = Leg_Force_Calc( &right, chassis_move.joint_motor[2].para.tor,
								chassis_move.joint_motor[3].para.tor );
	data_view[7] = right.F_N;
	if( chassis_move.recover_flag == 0 && right.F_N < 0.0f && chassis_move.leg_change_flag == 0 )
	{ // 离地了
		right.OffGround_flag = 1;
		chassis_move.wheel_motor[0].wheel_T = 0.0f;
		right.Tp = 0;
		right.Tp -= LQR_K_R[6] * err[0];
		right.Tp -= LQR_K_R[7] * err[1];
	}
	else
	{
		right.OffGround_flag = 0;
		right.F0 -= chassis_move.roll_f0;
	}

	Leg_Saturate( &right.F0, -1.0f * MAX_F0, MAX_F0 );

	if( left.OffGround_flag == 1 && right.OffGround_flag == 1 )
	{
		chassis_move.body_offground_flag = 1;
		chassis_move.x_filter = 0.0f;
		chassis_move.x_set = 0.0f;
		chassis_move.turn_set = chassis_move.total_yaw;
	}
	else
	{
		chassis_move.body_offground_flag = 0;
	}
	data_view[9] = left.OffGround_flag;
	data_view[10] = right.OffGround_flag;
	right.j11 = ( right.l1 * arm_sin_f32( right.phi0 - right.phi3 ) * arm_sin_f32( right.phi1 - right.phi2 ) ) /
				arm_sin_f32( right.phi3 - right.phi2 );
	right.j12 = ( right.l1 * arm_cos_f32( right.phi0 - right.phi3 ) * arm_sin_f32( right.phi1 - right.phi2 ) ) /
				( right.L0 * arm_sin_f32( right.phi3 - right.phi2 ) );
	right.j21 = ( right.l4 * arm_sin_f32( right.phi0 - right.phi2 ) * arm_sin_f32( right.phi3 - right.phi4 ) ) /
				arm_sin_f32( right.phi3 - right.phi2 );
	right.j22 = ( right.l4 * arm_cos_f32( right.phi0 - right.phi2 ) * arm_sin_f32( right.phi3 - right.phi4 ) ) /
				( right.L0 * arm_sin_f32( right.phi3 - right.phi2 ) );

	right.torque_set[0] = right.j11 * right.F0 + right.j12 * right.Tp;
	right.torque_set[1] = right.j21 * right.F0 + right.j22 * right.Tp;

	//	Leg_Saturate (&chassis_move.wheel_motor[0].wheel_T, -1.0f * MAX_TORQUE_DJI3508, MAX_TORQUE_DJI3508);
	Leg_Saturate( &right.torque_set[0], -1.0f * MAX_TORQUE_DM4310, MAX_TORQUE_DM4310 );
	Leg_Saturate( &right.torque_set[1], -1.0f * MAX_TORQUE_DM4310, MAX_TORQUE_DM4310 );
}

// TODO:跳跃：分阶段，缩腿，给支持力
