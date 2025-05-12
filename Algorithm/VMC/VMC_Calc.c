#include "VMC_Calc.h"
#include "INS_Task.h"

#include "Chassis_Leg_Task.h"

void VMC_Init( vmc_leg_t *vmc ) // 给杆长赋值
{
	vmc->l5 = 0.11f; // AE长度 //单位为m
	vmc->l1 = 0.15f; // 单位为m
	vmc->l2 = 0.27f; // 单位为m
	vmc->l3 = 0.27f; // 单位为m
	vmc->l4 = 0.15f; // 单位为m
}

void VMC_Calc_Base_Data_Right( vmc_leg_t *vmc, INS_t *ins, float dt ) // 计算theta和d_theta给lqr用，同时也计算腿长L0
{
	static float pitch_r = 0.0f;
	static float pitch_gyro_r = 0.0f;

	pitch_r = chassis_move.pitch_r;
	pitch_gyro_r = chassis_move.pitch_gyro_r;

	vmc->XD = vmc->l5 + vmc->l4 * arm_cos_f32( vmc->phi4 ); // D的x坐标
	vmc->YD = vmc->l4 * arm_sin_f32( vmc->phi4 );           // D的y坐标
	vmc->XB = vmc->l1 * arm_cos_f32( vmc->phi1 );           // B的x坐标
	vmc->YB = vmc->l1 * arm_sin_f32( vmc->phi1 );           // B的y坐标

	vmc->l_BD = sqrt(
			( ( vmc->XD - vmc->XB ) * ( vmc->XD - vmc->XB ) ) + ( ( vmc->YD - vmc->YB ) * ( vmc->YD - vmc->YB ) ) );

	vmc->A0 = 2 * vmc->l2 * ( vmc->XD - vmc->XB );
	vmc->B0 = 2 * vmc->l2 * ( vmc->YD - vmc->YB );
	vmc->C0 = vmc->l2 * vmc->l2 + vmc->l_BD * vmc->l_BD - vmc->l3 * vmc->l3;
	vmc->phi2 = 2 *
				atan2f( ( vmc->B0 + sqrt( vmc->A0 * vmc->A0 + vmc->B0 * vmc->B0 - vmc->C0 * vmc->C0 ) ),
						vmc->A0 + vmc->C0 );
	vmc->phi3 = atan2f( vmc->YB - vmc->YD + vmc->l2 * arm_sin_f32( vmc->phi2 ),
						vmc->XB - vmc->XD + vmc->l2 * arm_cos_f32( vmc->phi2 ) );
	// C点直角坐标
//	vmc->XC = vmc->l1 * arm_cos_f32( vmc->phi1 ) + vmc->l2 * arm_cos_f32( vmc->phi2 );
//	vmc->YC = vmc->l1 * arm_sin_f32( vmc->phi1 ) + vmc->l2 * arm_sin_f32( vmc->phi2 );
	vmc->XC = vmc->XB + vmc->l2 * arm_cos_f32( vmc->phi2 );
	vmc->YC = vmc->YB + vmc->l2 * arm_sin_f32( vmc->phi2 );
	// C点极坐标
	vmc->L0 = sqrt( ( vmc->XC - vmc->l5 / 2.0f ) * ( vmc->XC - vmc->l5 / 2.0f ) + vmc->YC * vmc->YC );

	vmc->phi0 = atan2f( vmc->YC, ( vmc->XC - vmc->l5 / 2.0f ) ); // phi0用于计算lqr需要的theta
	vmc->alpha = pi / 2.0f - vmc->phi0;

	if( vmc->first_flag == 0 )
	{
		vmc->last_phi0 = vmc->phi0;
		vmc->first_flag = 1;
	}
	vmc->d_phi0 = ( vmc->phi0 - vmc->last_phi0 ) / dt; // 计算phi0变化率，d_phi0用于计算lqr需要的d_theta
	vmc->d_alpha = 0.0f - vmc->d_phi0;

	vmc->theta = pi / 2.0f - pitch_r - vmc->phi0; // 得到状态变量1
	vmc->d_theta = ( -pitch_gyro_r - vmc->d_phi0 );   // 得到状态变量2

	vmc->last_phi0 = vmc->phi0;

	vmc->d_L0 = ( vmc->L0 - vmc->last_L0 ) / dt;      // 腿长L0的一阶导数
	vmc->dd_L0 = ( vmc->d_L0 - vmc->last_d_L0 ) / dt; // 腿长L0的二阶导数

	vmc->last_d_L0 = vmc->d_L0;
	vmc->last_L0 = vmc->L0;

	vmc->dd_theta = ( vmc->d_theta - vmc->last_d_theta ) / dt;
	vmc->last_d_theta = vmc->d_theta;
}

void VMC_Calc_Base_Data_Left( vmc_leg_t *vmc, INS_t *ins, float dt ) // 计算theta和d_theta给lqr用，同时也计算腿长L0
{
	static float pitch_l = 0.0f;
	static float pitch_gyro_l = 0.0f;

	pitch_l = chassis_move.pitch_l;
	pitch_gyro_l = chassis_move.pitch_gyro_l;

	vmc->YD = vmc->l4 * arm_sin_f32( vmc->phi4 );           // D的y坐标
	vmc->YB = vmc->l1 * arm_sin_f32( vmc->phi1 );           // B的y坐标
	vmc->XD = vmc->l5 + vmc->l4 * arm_cos_f32( vmc->phi4 ); // D的x坐标
	vmc->XB = vmc->l1 * arm_cos_f32( vmc->phi1 );           // B的x坐标

	vmc->l_BD = sqrt(
			( vmc->XD - vmc->XB ) * ( vmc->XD - vmc->XB ) + ( vmc->YD - vmc->YB ) * ( vmc->YD - vmc->YB ) );

	vmc->A0 = 2 * vmc->l2 * ( vmc->XD - vmc->XB );
	vmc->B0 = 2 * vmc->l2 * ( vmc->YD - vmc->YB );
	vmc->C0 = vmc->l2 * vmc->l2 + vmc->l_BD * vmc->l_BD - vmc->l3 * vmc->l3;
	vmc->phi2 = 2 *
				atan2f( ( vmc->B0 + sqrt( vmc->A0 * vmc->A0 + vmc->B0 * vmc->B0 - vmc->C0 * vmc->C0 ) ),
						vmc->A0 + vmc->C0 );
	vmc->phi3 = atan2f( vmc->YB - vmc->YD + vmc->l2 * arm_sin_f32( vmc->phi2 ),
						vmc->XB - vmc->XD + vmc->l2 * arm_cos_f32( vmc->phi2 ) );
	// C点直角坐标
//	vmc->XC = vmc->l1 * arm_cos_f32( vmc->phi1 ) + vmc->l2 * arm_cos_f32( vmc->phi2 );
//	vmc->YC = vmc->l1 * arm_sin_f32( vmc->phi1 ) + vmc->l2 * arm_sin_f32( vmc->phi2 );
	vmc->XC = vmc->XB + vmc->l2 * arm_cos_f32( vmc->phi2 );
	vmc->YC = vmc->YB + vmc->l2 * arm_sin_f32( vmc->phi2 );
	// C点极坐标
	//	vmc -> L0 = sqrt ((vmc -> XC - vmc -> l5 / 2.0f) * (vmc -> XC - vmc -> l5 / 2.0f) + vmc -> YC * vmc -> YC);
	//
	//	vmc -> phi0 = atan2f (vmc -> YC, (vmc -> XC - vmc -> l5 / 2.0f));//phi0用于计算lqr需要的theta

	vmc->alpha = pi / 2.0f - vmc->phi0;

	if( vmc->first_flag == 0 )
	{
		vmc->last_phi0 = vmc->phi0;
		vmc->first_flag = 1;
	}
	vmc->d_phi0 = ( vmc->phi0 - vmc->last_phi0 ) / dt; // 计算phi0变化率，d_phi0用于计算lqr需要的d_theta
	vmc->d_alpha = 0.0f - vmc->d_phi0;

	vmc->theta = pi / 2.0f - pitch_l - vmc->phi0; // 得到状态变量1
	vmc->d_theta = ( -pitch_gyro_l - vmc->d_phi0 );   // 得到状态变量2

	vmc->last_phi0 = vmc->phi0;

	vmc->d_L0 = ( vmc->L0 - vmc->last_L0 ) / dt;      // 腿长L0的一阶导数
	vmc->dd_L0 = ( vmc->d_L0 - vmc->last_d_L0 ) / dt; // 腿长L0的二阶导数

	vmc->last_d_L0 = vmc->d_L0;
	vmc->last_L0 = vmc->L0;

	vmc->dd_theta = ( vmc->d_theta - vmc->last_d_theta ) / dt;
	vmc->last_d_theta = vmc->d_theta;
}

void VMC_Calc_T_Joint( vmc_leg_t *vmc ) // 计算期望的关节输出力矩
{
	vmc->j11 = ( vmc->l1 * arm_sin_f32( vmc->phi0 - vmc->phi3 ) * arm_sin_f32( vmc->phi1 - vmc->phi2 ) ) /
			   arm_sin_f32( vmc->phi3 - vmc->phi2 );
	vmc->j12 = ( vmc->l1 * arm_cos_f32( vmc->phi0 - vmc->phi3 ) * arm_sin_f32( vmc->phi1 - vmc->phi2 ) ) /
			   ( vmc->L0 * arm_sin_f32( vmc->phi3 - vmc->phi2 ) );
	vmc->j21 = ( vmc->l4 * arm_sin_f32( vmc->phi0 - vmc->phi2 ) * arm_sin_f32( vmc->phi3 - vmc->phi4 ) ) /
			   arm_sin_f32( vmc->phi3 - vmc->phi2 );
	vmc->j22 = ( vmc->l4 * arm_cos_f32( vmc->phi0 - vmc->phi2 ) * arm_sin_f32( vmc->phi3 - vmc->phi4 ) ) /
			   ( vmc->L0 * arm_sin_f32( vmc->phi3 - vmc->phi2 ) );

	vmc->torque_set[0] = vmc->j11 * vmc->F0 + vmc->j12 * vmc->Tp; // 得到RightFront的输出轴期望力矩，F0为五连杆机构末端沿腿的推力
	vmc->torque_set[1] = vmc->j21 * vmc->F0 + vmc->j22 * vmc->Tp; // 得到RightBack的输出轴期望力矩，Tp为沿中心轴的力矩
}

uint8_t Ground_Detection_R( vmc_leg_t *vmc, INS_t *ins )
{
	vmc->F_N = vmc->F0 * arm_cos_f32( vmc->theta ) + vmc->Tp * arm_sin_f32( vmc->theta ) / vmc->L0 +
			   6.0f; // 腿部机构的力+轮子重力，这里忽略了轮子质量*驱动轮竖直方向运动加速度
	//	vmc->F_N=vmc->F0*arm_cos_f32(vmc->theta)+vmc->Tp*arm_sin_f32(vmc->theta)/vmc->L0
	//+0.6f*(ins->MotionAccel_n[2]-vmc->dd_L0*arm_cos_f32(vmc->theta)+2.0f*vmc->d_L0*vmc->d_theta*arm_sin_f32(vmc->theta)+vmc->L0*vmc->dd_theta*arm_sin_f32(vmc->theta)+vmc->L0*vmc->d_theta*vmc->d_theta*arm_cos_f32(vmc->theta));

	if( vmc->F_N < 5.0f )
	{ // 离地了
		return 1;
	}
	else
	{
		return 0;
	}
}

uint8_t Ground_Detection_L( vmc_leg_t *vmc, INS_t *ins )
{
	vmc->F_N = vmc->F0 * arm_cos_f32( vmc->theta ) + vmc->Tp * arm_sin_f32( vmc->theta ) / vmc->L0 +
			   6.0f; // 腿部机构的力+轮子重力，这里忽略了轮子质量*驱动轮竖直方向运动加速度
	//	vmc->F_N=vmc->F0*arm_cos_f32(vmc->theta)+vmc->Tp*arm_sin_f32(vmc->theta)/vmc->L0
	//+0.6f*(ins->MotionAccel_n[2]-vmc->dd_L0*arm_cos_f32(vmc->theta)+2.0f*vmc->d_L0*vmc->d_theta*arm_sin_f32(vmc->theta)+vmc->L0*vmc->dd_theta*arm_sin_f32(vmc->theta)+vmc->L0*vmc->d_theta*vmc->d_theta*arm_cos_f32(vmc->theta));

	if( vmc->F_N < 5.0f )
	{ // 离地了
		return 1;
	}
	else
	{
		return 0;
	}
}

float LQR_K_Calc( float *coe, float len )
{
	return ( ( coe[0] * ( len * len * len ) ) + ( coe[1] * ( len * len ) ) + ( coe[2] * len ) + coe[3] );
}

float Leg_Force_Calc( vmc_leg_t *vmc, float T1, float T2 )
{
	static float det = 0;
	det = vmc->j11 * vmc->j22 - vmc->j12 * vmc->j21;
	vmc->inv_j11 = vmc->j22 / det;
	vmc->inv_j12 = -vmc->j21 / det;
	vmc->inv_j21 = -vmc->j12 / det;
	vmc->inv_j22 = vmc->j11 / det;

	vmc->mea_F = vmc->inv_j11 * T1 + vmc->inv_j12 * T2;
	//	vmc -> mea_Tp = vmc -> inv_j21 * T1 + vmc -> inv_j22 * T2;
	//	vmc -> p = vmc -> mea_F * arm_cos_f32 (vmc -> theta)
	//			+ vmc -> mea_Tp * arm_sin_f32 (vmc -> theta) / vmc -> L0;
	return vmc->mea_F;
}
