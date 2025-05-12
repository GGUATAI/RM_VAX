#include "Message_Center_Task.h"

#include "Observe_Task.h"
#include "Chassis_L_Task.h"
#include "Chassis_R_Task.h"

#include "dm_motor.h"

osThreadId_t message_center_task_handel;

void Message_Center_Init( void )
{
	const osThreadAttr_t attr = {
			.name = "Message_Center_Task",
			.stack_size = 128 * 8,
			.priority = ( osPriority_t )osPriorityRealtime7,
	};
	message_center_task_handel = osThreadNew( Message_Center_Task, NULL, &attr );
}

uint32_t message_center_diff;

void Message_Center_Task( void *argument )
{
	uint32_t left_beat;
	uint32_t right_beat;
	uint8_t trans_l_flag;
	uint8_t trans_r_flag;
	
	uint32_t time = osKernelGetTickCount( );

	left_beat = 0;
	right_beat = 0;

	while( 1 )
	{
		if( ( chassis_l_init_flag == 1 ) && ( chassis_r_init_flag == 1 ) )
		{
			left_beat++;
			right_beat++;

			if( chassis_move.start_flag == 1 )
			{
				if( ( left_beat % 2 ) == 0 )
				{
					mit_ctrl( &hfdcan1, chassis_move.joint_motor[3].para.id, 0.0f, 0.0f, 0.0f, 0.0f, left
							.torque_set[1] ); // left.torque_set[1]

					mit_ctrl( &hfdcan1, chassis_move.joint_motor[2].para.id, 0.0f, 0.0f, 0.0f, 0.0f, left
							.torque_set[0] ); // left.torque_set[0]
				}
				else if( ( right_beat % 1 ) == 0 )
				{
					mit_ctrl( &hfdcan1, chassis_move.joint_motor[1].para.id, 0.0f, 0.0f, 0.0f, 0.0f,
							  right.torque_set[1] ); // right.torque_set[1]

					mit_ctrl( &hfdcan1, chassis_move.joint_motor[0].para.id, 0.0f, 0.0f, 0.0f, 0.0f,
							  right.torque_set[0] ); // right.torque_set[0]
				}
				dji3508_ctrl( &hfdcan3, chassis_move.wheel_motor[0].wheel_T,
							  chassis_move.wheel_motor[1].wheel_T ); // 右边边轮毂电机
			}
			else if( chassis_move.start_flag == 0 )
			{
				if( ( left_beat % 2 ) == 0 )
				{
					mit_ctrl( &hfdcan1, chassis_move.joint_motor[3].para.id, 0.0f, 0.0f, 0.0f, 0.0f,
							  0.0f ); // left.torque_set[1]
//			osDelay( CHASSIS_L_TIME );
					mit_ctrl( &hfdcan1, chassis_move.joint_motor[2].para
							.id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f ); // left.torque_set[0]
//			osDelay( CHASSIS_L_TIME );
				}
				else if( ( right_beat % 1 ) == 0 )
				{
					mit_ctrl( &hfdcan1, chassis_move.joint_motor[1].para.id, 0.0f, 0.0f, 0.0f, 0.0f,
							  0.0f ); // right.torque_set[1]
//			osDelay( CHASSIS_R_TIME );
					mit_ctrl( &hfdcan1, chassis_move.joint_motor[0].para.id, 0.0f, 0.0f, 0.0f, 0.0f,
							  0.0f ); // right.torque_set[0]
// 			osDelay( CHASSIS_R_TIME );
				}
//		mit_ctrl( &hfdcan1, chassis_move.joint_motor[4].para.id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f );
//		mit_ctrl( &hfdcan1, chassis_move.joint_motor[5].para.id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f );
				dji3508_ctrl( &hfdcan3, 0, 0 ); // 右边边轮毂电机
			}
			// 这里可以添加消息中心的处理逻辑，比如接收和发送消息等
		}
		message_center_diff = osKernelGetTickCount( ) - time;
		time = osKernelGetTickCount( );
		osDelayUntil( time + MESSAGE_CENTER_TASK_PERIOD );
	}
}
