/**
  *********************************************************************
  * @file      chassisL_task.c/h
  * @brief     该任务控制左半部分的电机，分别是两个DM4310和一个DM6215，这三个电机挂载在can2总线上
    *						 从底盘上往下看，左上角的DM4310发送id为8、接收id为4，
    *						 左下角的DM4310发送id为6、接收id为3，
    *						 左边DM轮毂电机发送id为1、接收id为0。
  * @note
  * @history
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  *********************************************************************
  */

#include "Chassis_L_Task.h"

#include "INS_Task.h"
#include "Observe_Task.h"

#include "bsp_can.h"

#include "VMC_calc.h"
#include "pid.h"

osThreadId_t chassis_l_task_handel;

float LQR_K_L[12] = PARA;

void Chassis_L_Init( void )
{
	osThreadAttr_t attr = {
			.name = "Chassis_L_Task",
			.stack_size = 128 * 8,
			.priority = ( osPriority_t )osPriorityRealtime7, };
	chassis_l_task_handel = osThreadNew( Chassis_L_Task, NULL, &attr );
}

uint32_t chassis_l_diff;
uint8_t chassis_l_init_flag;

void Chassis_L_Task( void *argument )
{
	while( INS.ins_flag == 0 )
	{ // 等待加速度收敛
		osDelay( 1 );
	}
	
	Chassis_L_Base_Init( &chassis_move, &left, &LegL_Pid ); // 初始化左边两个关节电机和左边轮毂电机的id和控制模式、初始化腿部
	chassis_l_init_flag = 1;
	
	uint32_t time = osKernelGetTickCount( );
	while( 1 )
	{
		//		Chassis_L_Feedback_Update (&chassis_move, &left, &INS);//更新数据
		//
		//		Chassis_L_Control_Loop (&chassis_move, &left, &INS, LQR_K_L, &LegL_Pid);//控制计算
		Left_Control( );

		chassis_l_diff = osKernelGetTickCount( ) - time;
		time = osKernelGetTickCount( );
		osDelayUntil( time + CHASSIS_L_TASK_PERIOD );
	}
}

void Chassis_L_Base_Init( chassis_leg_t *chassis, vmc_leg_t *vmc, pid_t *legl )
{
	const static float legl_pid[3] = { LEG_PID_KP, LEG_PID_KI, LEG_PID_KD };

	joint_motor_init( &chassis->joint_motor[2], 2, MIT_MODE ); // 发送id为2
	joint_motor_init( &chassis->joint_motor[3], 3, MIT_MODE ); // 发送id为3

	save_pos_zero( &hfdcan1, chassis->joint_motor[2].para.id, MIT_MODE );
	save_pos_zero( &hfdcan1, chassis->joint_motor[3].para.id, MIT_MODE );

	VMC_Init( vmc ); // 给杆长赋值

	PID_init( legl, PID_POSITION, legl_pid, LEG_PID_MAX_OUT, LEG_PID_MAX_IOUT ); // 腿长pid

	for( int j = 0; j < 10; j++ )
	{
		enable_motor_mode( &hfdcan1, chassis->joint_motor[2].para.id, chassis->joint_motor[2].mode );
	}
	osDelay(200);
	for( int j = 0; j < 10; j++ )
	{
		enable_motor_mode( &hfdcan1, chassis->joint_motor[3].para.id, chassis->joint_motor[3].mode );
	}
	osDelay(200);
}

void Chassis_L_Feedback_Update( chassis_leg_t *chassis, vmc_leg_t *vmc, INS_t *ins )
{
	vmc->phi1 = pi / 2.0f + chassis->joint_motor[2].para.pos + 0.10472f;
	vmc->phi4 = pi / 2.0f + chassis->joint_motor[3].para.pos - 0.10472f;

	chassis->pitch_l = 0.0f - ins->Pitch;
	chassis->pitch_gyro_l = 0.0f - ins->Gyro[0];
}

extern uint8_t right_flag;
uint8_t left_flag;

void Chassis_L_Control_Loop( chassis_leg_t *chassis, vmc_leg_t *vmc_l, INS_t *ins, float *LQR_K, pid_t *leg )
{
	static float err[6] = { 0.0f };
	VMC_Calc_Base_Data_Left( vmc_l, ins,
							 ( ( float )CHASSIS_L_TIME ) * 3.0f /
							 1000.0f ); // 计算theta和d_theta给lqr用，同时也计算左腿长L0,该任务控制周期是3*0.001秒

	for( int i = 0; i < 12; i++ )
	{
		//		LQR_K[i] = LQR_K_Calc (&Poly_Coefficient[i][0], vmc_l -> L0);
		LQR_K[i] = LQR_K_L[i];
	}
	err[0] = vmc_l->theta - 0.0f;
	err[1] = vmc_l->d_theta - 0.0f;
	err[2] = chassis->x_set - chassis->x_filter;
	err[3] = chassis->v_set - chassis->v_filter;
	err[4] = chassis->pitch_l - 0.0f + ( 0.24f - 0.25f ) / 2;
	chassis->wheel_motor[1].wheel_T = ( LQR_K[0] * err[0] + LQR_K[1] * err[1] + LQR_K[2] * err[2] + LQR_K[3] * err[3] +
										LQR_K[4] * err[4] + LQR_K[5] * err[5] );

	// 右边髋关节输出力矩
	vmc_l->Tp = ( LQR_K[6] * err[0] + LQR_K[7] * err[1] + LQR_K[8] * err[2] + LQR_K[9] * err[3] + LQR_K[10] * err[4] +
				  LQR_K[11] * err[5] );

	//	data_view[0] = LQR_K[0] * err[0];
	//	data_view[1] = LQR_K[1] * err[1];
	//	data_view[2] = LQR_K[2] * err[2];
	//	data_view[3] = LQR_K[3] * err[3];
	//	data_view[4] = LQR_K[4] * err[4];
	//	data_view[5] = LQR_K[5] * err[5];
	//	data_view[6] = chassis -> wheel_motor[1] . wheel_T;

	// data_view[0] = vmc_l -> theta;
	// data_view[1] = vmc_l -> d_theta;

	//	chassis -> wheel_motor[1] . wheel_T = chassis -> wheel_motor[1] . wheel_T - chassis -> turn_T;    //轮毂电机输出力矩

	//	vmc_l -> Tp = vmc_l -> Tp + chassis -> leg_tp;//髋关节输出力矩

	vmc_l->F0 = MG / arm_cos_f32( vmc_l->theta ) + PID_Calc( leg, vmc_l->L0, chassis->leg_set ); // 前馈+pd

	left_flag = Ground_Detection_L( vmc_l, ins ); // 左腿离地检测

	if( chassis->recover_flag == 0 )
	{ // 倒地自起不需要检测是否离地
		if( left_flag == 1 && right_flag == 1 && vmc_l->leg_flag == 0 )
		{ // 当两腿同时离地并且遥控器没有在控制腿的伸缩时，才认为离地
			chassis->wheel_motor[1].wheel_T = 0.0f;
			vmc_l->Tp = LQR_K[6] * ( vmc_l->theta - 0.0f ) + LQR_K[7] * ( vmc_l->d_theta - 0.0f );

			chassis->x_filter = 0.0f; // 对位移清零
			chassis->x_set = chassis->x_filter;
			chassis->turn_set = chassis->total_yaw;
			vmc_l->Tp = vmc_l->Tp + chassis->leg_tp;
		}
		else
		{                       // 没有离地
			vmc_l->leg_flag = 0; // 置为0

			vmc_l->F0 = vmc_l->F0 + chassis->roll_f0; // roll轴补偿取反然后加上去
		}
	}
	else if( chassis->recover_flag == 1 )
	{
		vmc_l->Tp = 0.0f;
	}

	Leg_Saturate( &vmc_l->F0, -1.0f * MAX_F0, MAX_F0 ); // 限幅

	VMC_Calc_T_Joint( vmc_l ); // 计算期望的关节输出力矩

	//	data_view[7] = vmc_l -> torque_set[1];
	//	data_view[8] = vmc_l -> torque_set[0];

	// 额定扭矩
	Leg_Saturate( &chassis->wheel_motor[1].wheel_T, -1.0f * MAX_TORQUE_DJI3508, MAX_TORQUE_DJI3508 );
	Leg_Saturate( &vmc_l->torque_set[1], -1.0f * MAX_TORQUE_DM4310, MAX_TORQUE_DM4310 );
	Leg_Saturate( &vmc_l->torque_set[0], -1.0f * MAX_TORQUE_DM4310, MAX_TORQUE_DM4310 );
}

void Left_Control( void )
{
	static uint32_t left_dwt = 0;
	static float dt = 0;
	static float err[6] = { 0.0f };

	left.phi1 = pi / 2 + chassis_move.joint_motor[2].para.pos + 1.88106048f;
	left.phi4 = pi / 2 + chassis_move.joint_motor[3].para.pos - 1.88106048f;
	//	chassis_move.pitch_l = - INS.Pitch;
	//	chassis_move.pitch_gyro_l = - INS.Gyro[0];
	left.pitch = -INS.Pitch;
	left.d_pitch = -INS.Gyro[0];

	left.YD = left.l4 * arm_sin_f32( left.phi4 );
	left.YB = left.l1 * arm_sin_f32( left.phi1 );
	left.XD = left.l5 + left.l4 * arm_cos_f32( left.phi4 );
	left.XB = left.l1 * arm_cos_f32( left.phi1 );

	left.l_BD = sqrt( ( left.XD - left.XB ) * ( left.XD - left.XB ) + ( left.YD - left.YB ) * ( left.YD - left.YB ) );

	left.A0 = 2 * left.l2 * ( left.XD - left.XB );
	left.B0 = 2 * left.l2 * ( left.YD - left.YB );
	left.C0 = left.l2 * left.l2 + left.l_BD * left.l_BD - left.l3 * left.l3;
	left.phi2 = 2 * atan2f( ( left.B0 + sqrt( left.A0 * left.A0 + left.B0 * left.B0 - left.C0 * left.C0 ) ),
							left.A0 + left.C0 );
	left.phi3 = atan2f(
			left.YB - left.YD + left.l2 * arm_sin_f32( left.phi2 ),
			left.XB - left.XD + left.l2 * arm_cos_f32( left.phi2 ) );

	left.XC = left.l1 * arm_cos_f32( left.phi1 ) + left.l2 * arm_cos_f32( left.phi2 );
	left.YC = left.l1 * arm_sin_f32( left.phi1 ) + left.l2 * arm_sin_f32( left.phi2 );

	//	left.L0 = sqrt((left.XC - left.l5 / 2.0f) * (left.XC - left.l5 / 2.0f) + left.YC * left.YC);
	//
	//	left.phi0 = atan2f(left.YC, (left.XC - left.l5 / 2.0f));
	/////////////////////////////////////更改重心///////////////////////////////////////
	left.L0 = sqrt( ( left.XC - left.l5 / 2.0f ) * ( left.XC - left.l5 / 2.0f ) + left.YC * left.YC );

	left.phi0 = atan2f( left.YC, ( left.XC - left.l5 / 2.0f ) );
	/////////////////////////////////////////////////////////////////////////////
	left.alpha = pi / 2.0f - left.phi0;

	if( dt == 0 )
	{
		left.last_phi0 = left.phi0;
	}

	dt = DWT_GetDeltaT( &left_dwt );
	left.d_phi0 = ( left.phi0 - left.last_phi0 ) / dt;

	left.d_alpha = 0.0f - left.d_phi0;

	left.theta = pi / 2.0f - left.pitch - left.phi0;
	left.d_theta = -left.d_pitch - left.d_phi0;

	left.last_phi0 = left.phi0;

	left.d_L0 = ( left.L0 - left.last_L0 ) / dt;
	left.dd_L0 = ( left.d_L0 - left.last_d_L0 ) / dt;

	left.last_L0 = left.L0;
	left.last_d_L0 = left.d_L0;

	left.dd_theta = ( left.d_theta - left.last_d_theta ) / dt;
	left.last_d_theta = left.d_theta;

	left.v = chassis_move.v_filter;
	left.x = chassis_move.x_filter;

	left.v_tar = chassis_move.v_set;
	left.x_tar = chassis_move.x_set;

	for( int i = 0; i < 12; i++ )
	{
		LQR_K_L[i] = LQR_K_Calc( &Poly_Coefficient[i][0], left.L0 );
	}

	err[0] = 0.0f - left.theta;
	err[1] = 0.0f - left.d_theta;
	err[2] = left.x_tar - left.x;
	err[3] = left.v_tar - left.v;
	err[4] = 0.0f - left.pitch;
	err[5] = 0.0f - left.d_pitch;

	chassis_move.wheel_motor[1].wheel_T = 0.0f;
	for( int i = 0; i < 6; i++ )
	{
		chassis_move.wheel_motor[1].wheel_T += LQR_K_L[i] * err[i];
	}
	// 转向环
	chassis_move.wheel_motor[1].wheel_T += chassis_move.turn_T;

	left.Tp = 0;
	for( int i = 6; i < 12; i++ )
	{
		left.Tp -= LQR_K_L[i] * err[i - 6];
	}
	// 防劈腿
	//	left.Tp += chassis_move.leg_tp;

	// 支持力
	left.F0 = MG / arm_cos_f32( left.theta ) + PID_Calc( &LegL_Pid, left.L0, chassis_move.leg_set );

	// 反解支持力
	//	left. F_N = left. F0 * arm_cos_f32 (left. theta) + left. Tp * arm_sin_f32 (left. theta) / left. L0 ;//腿部机构的力+轮子重力，这里忽略了轮子质量*驱动轮竖直方向运动加速度
	//	vmc->F_N=vmc->F0*arm_cos_f32(vmc->theta)+vmc->Tp*arm_sin_f32(vmc->theta)/vmc->L0
	//+0.6f*(ins->MotionAccel_n[2]-vmc->dd_L0*arm_cos_f32(vmc->theta)+2.0f*vmc->d_L0*vmc->d_theta*arm_sin_f32(vmc->theta)+vmc->L0*vmc->dd_theta*arm_sin_f32(vmc->theta)+vmc->L0*vmc->d_theta*vmc->d_theta*arm_cos_f32(vmc->theta));
	left.F_N = Leg_Force_Calc( &left, chassis_move.joint_motor[0].para.tor, chassis_move.joint_motor[1].para.tor );
	data_view[8] = left.F_N;
	if( chassis_move.recover_flag == 0 && left.F_N < 0.0f && chassis_move.leg_change_flag == 0 )
	{ // 离地了
		left.OffGround_flag = 1;
		chassis_move.wheel_motor[1].wheel_T = 0.0f;
		//		left.Tp =0;
		left.Tp = 0;
		left.Tp -= LQR_K_L[6] * err[0];
		left.Tp -= LQR_K_L[7] * err[1];
	}
	else
	{
		left.OffGround_flag = 0;
		left.F0 += chassis_move.roll_f0;
	}

	Leg_Saturate( &left.F0, -1.0f * MAX_F0, MAX_F0 );

	left.j11 = ( left.l1 * arm_sin_f32( left.phi0 - left.phi3 ) * arm_sin_f32( left.phi1 - left.phi2 ) ) /
			   arm_sin_f32( left.phi3 - left.phi2 );
	left.j12 = ( left.l1 * arm_cos_f32( left.phi0 - left.phi3 ) * arm_sin_f32( left.phi1 - left.phi2 ) ) /
			   ( left.L0 * arm_sin_f32( left.phi3 - left.phi2 ) );
	left.j21 = ( left.l4 * arm_sin_f32( left.phi0 - left.phi2 ) * arm_sin_f32( left.phi3 - left.phi4 ) ) /
			   arm_sin_f32( left.phi3 - left.phi2 );
	left.j22 = ( left.l4 * arm_cos_f32( left.phi0 - left.phi2 ) * arm_sin_f32( left.phi3 - left.phi4 ) ) /
			   ( left.L0 * arm_sin_f32( left.phi3 - left.phi2 ) );

	left.torque_set[0] = left.j11 * left.F0 + left.j12 * left.Tp;
	left.torque_set[1] = left.j21 * left.F0 + left.j22 * left.Tp;

	//	Leg_Saturate(&chassis_move.wheel_motor[1].wheel_T, -1.0f * MAX_TORQUE_DJI3508, MAX_TORQUE_DJI3508);
	Leg_Saturate( &left.torque_set[1], -1.0f * MAX_TORQUE_DM4310, MAX_TORQUE_DM4310 );
	Leg_Saturate( &left.torque_set[0], -1.0f * MAX_TORQUE_DM4310, MAX_TORQUE_DM4310 );
}

// TODO:跳跃：分阶段，缩腿，给支持力
