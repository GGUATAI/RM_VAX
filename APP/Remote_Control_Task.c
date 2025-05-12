/**
  *********************************************************************
  * @file      Remote_Control_Task.c/h
  * @brief     该任务是读取并处理天地飞传来的遥控数据，
  *           将遥控数据转化为期望的速度、期望的转角、期望的腿长等
  * @note
  * @history
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  *********************************************************************
  */

#include "Remote_Control_Task.h"

#include "Chassis_R_Task.h"
#include "Chassis_L_Task.h"
#include "Observe_Task.h"
#include "INS_Task.h"
#include "Gimbal_Task.h"

#include "gpio.h"

osThreadId_t remote_control_task_handel;

float map_range( float input, float in_min, float in_max, float out_min, float out_max )
{
	return ( input - in_min ) * ( out_max - out_min ) / ( in_max - in_min ) + out_min;
}

void Remote_Control_Init( void )
{
	const osThreadAttr_t attr = {
			.name = "Remote_Control_Task",
			.stack_size = 128 * 8,
			.priority = ( osPriority_t )osPriorityNormal, };
	remote_control_task_handel = osThreadNew( Remote_Control_Task, NULL, &attr );
}

uint32_t remote_control_diff;

void Remote_Control_Task( void *argument )
{
	uint32_t time = osKernelGetTickCount( );
	static uint32_t RC_DWT = 0;
    static float dt = 0;
    dt = DWT_GetDeltaT(&RC_DWT);
	static uint32_t remoter_last_rx_time = 0;
	while( 1 )
	{
		//		if(remoter.sbus_recever_time - remoter_last_rx_time <= 500 && remoter.sbus_recever_time != 0)
		//		{
		//			sbus_frame_parse (&remoter, remoter_buff);
		//			remoter_last_rx_time = remoter.sbus_recever_time;
		//		}

		sbus_frame_parse( &remoter, remoter_buff );
		dt = DWT_GetDeltaT(&RC_DWT);
		if( (remoter.toggle.SF == RC_SW_UP) && (remoter.online == 1) )
		{
			chassis_move.start_flag = 1;
		}
		else
		{
			chassis_move.start_flag = 0;
			chassis_move.x_filter = 0.0f;
			chassis_move.x_set = chassis_move.x_filter;
			chassis_move.leg_set = LEG_INIT;
			chassis_move.turn_set = chassis_move.total_yaw;
//            gimbal_motor_tar_pos[0] = chassis_move.joint_motor[4].para.pos;
//            gimbal_motor_tar_pos[1] = chassis_move.joint_motor[5].para.pos;
		}
//		vofa_demo (left.torque_set[1], left.torque_set[0],
//				   chassis_move.wheel_motor[0].wheel_T, chassis_move.wheel_motor[1].wheel_T);
		switch( remoter.toggle.SA )
		{
			case RC_SW_UP:
				if( remoter.rc.ch[RC_CH_RY] )
				{
					chassis_move.leg_set += ( float )remoter.rc.ch[RC_CH_RY] * 0.0000001f; // 调腿长
					chassis_move.leg_change_flag = 1;
				}
				else
				{
					chassis_move.leg_change_flag = 0;
				}
				if( chassis_move.leg_set > LEG_MAX )
				{
					chassis_move.leg_set = LEG_MAX;
				}
				else if( chassis_move.leg_set < LEG_MIN )
				{
					chassis_move.leg_set = LEG_MIN;
				}
				if( remoter.toggle.SB == RC_SW_MID )
				{
					chassis_move.leg_set = LEG_INIT;
				}
				break;
			case RC_SW_MID:
				chassis_move.v_set = ( float )remoter.rc.ch[RC_CH_RY] * 0.0012f;
				chassis_move.x_set += chassis_move.v_set * 0.00125f;
				chassis_move.turn_set -= ( float )remoter.rc.ch[RC_CH_RX] * 0.00001f;
//            data_view[9] = chassis_move.v_set;

//				gimbal_motor_tar_pos[0] -=(float)remoter.rc.ch[RC_CH_RX] * 0.0001f;
//				if(gimbal_motor_tar_pos[0] > 1) gimbal_motor_tar_pos[0] = 1;
//				else if(gimbal_motor_tar_pos[0] < -0.6f) gimbal_motor_tar_pos[0] = -0.6f;
//
//				gimbal_motor_tar_pos[0] -=(float)remoter.rc.ch[RC_CH_LX] * 0.0001f;
//				if(gimbal_motor_tar_pos[0] > PI/2) gimbal_motor_tar_pos[0] = PI/2;
//				else if(gimbal_motor_tar_pos[0] < -PI/2) gimbal_motor_tar_pos[0] = -PI/2;
//
//				gimbal_motor_tar_pos[1] = map_range ((float )remoter.rc.ch[RC_CH_LY],-671,671,-0.6,1);
//
//				data_view[10] = gimbal_motor_tar_pos[0];
//				data_view[11] = gimbal_motor_tar_pos[1];
				break;
			case RC_SW_DOWN:

				break;
			default:
				break;
		}
		switch (remoter.toggle.SB)
		{
		 case RC_SW_DOWN:
		enable_motor_mode( &hfdcan1, chassis_move.joint_motor[2].para.id, chassis_move.joint_motor[2].mode );
		enable_motor_mode( &hfdcan1, chassis_move.joint_motor[3].para.id, chassis_move.joint_motor[3].mode );
		enable_motor_mode( &hfdcan1, chassis_move.joint_motor[0].para.id, chassis_move.joint_motor[0].mode );
		enable_motor_mode( &hfdcan1, chassis_move.joint_motor[1].para.id, chassis_move.joint_motor[1].mode );
			 break;
		 default:
				break;
		}
        switch (remoter.toggle.SC)
        {
        case RC_SW_DOWN:
            remoter.rc.ch[RC_CH_LX] += 8;
            gimbal_motor_tar_pos[0] -= (float)remoter.rc.ch[RC_CH_LX] * 0.00001f;
            if (gimbal_motor_tar_pos[0] > PI / 2)
            {
                gimbal_motor_tar_pos[0] = PI / 2;
            }
            else if (gimbal_motor_tar_pos[0] < -PI / 2)
            {
                gimbal_motor_tar_pos[0] = -PI / 2;
            }

            gimbal_motor_tar_pos[1] = map_range((float)remoter.rc.ch[RC_CH_LY], -671, 671, -0.6, 1);
            switch (remoter.toggle.SD)
            {
            case RC_SW_UP:
                break;
//            case RC_SW_MID:
//                Power_OUT1_ON;
//                break;
//            case RC_SW_DOWN:
//                Power_OUT1_OFF;
//                break;
            default:
                break;
            }
            break;
        case RC_SW_MID:
            gimbal_motor_tar_pos[0] = map_range(pc_rx_communicate.motor_yaw, -1, 1, -PI / 2, PI / 2);
            gimbal_motor_tar_pos[1] = map_range(pc_rx_communicate.motor_pitch, -1, 1, -0.6, 0.6);
//            if (pc_rx_communicate.shoot)
//                Power_OUT1_ON;
//            else
//                Power_OUT1_OFF;
            break;
        }
		// 671

//        vofa_send_indefinite_len_data(data_view, DATA_VIEW_SEND_LEN);

		remote_control_diff = osKernelGetTickCount( ) - time;
		time = osKernelGetTickCount( );
		osDelayUntil( time + REMOTE_CONTROL_TASK_PERIOD );
	}
}

//void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
//{

//    if (huart->Instance == UART5)
//    {
//        if (Size <= BUFF_RC_RECEIVE_SIZE)
//        {
//            HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_RC_RECEIVE_SIZE * 2); // 接收完毕后重启
//            memcpy(remoter_buff, rx_buff, BUFF_RC_RECEIVE_SIZE);
//            remoter.sbus_recever_time = HAL_GetTick();

//            //			memset(rx_buff, 0, BUFF_RC_RECEIVE_SIZE);
//        }
//        else // 接收数据长度大于BUFF_RC_RECEIVE_SIZE，错误处理
//        {
//            HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_RC_RECEIVE_SIZE * 2); // 接收完毕后重启
//            memset(rx_buff, 0, BUFF_RC_RECEIVE_SIZE);
//        }
//    }
//    else if (huart->Instance == UART7)
//    {
//        if (Size == BUFF_REMOTER_SIZE && rx2_buff[0] == 0xAA && rx2_buff[1] == 0xBB && rx2_buff[Size - 2] == 0xCC &&
//            rx2_buff[Size - 1] == 0xDD)
//        {
//            HAL_UARTEx_ReceiveToIdle_DMA(&huart7, rx2_buff, BUFF_REMOTER_SIZE * 2); // 接收完毕后重启
//            memcpy(&LQR_K_R, rx2_buff + 2, sizeof(float) * 12);
//            memcpy(&LQR_K_L, rx2_buff + 2, sizeof(float) * 12);
//            data_view[14]++;
//            memset(rx2_buff, 0, BUFF_REMOTER_SIZE * 2);
//            chassis_move.x_filter = 0;
//            chassis_move.turn_set = chassis_move.total_yaw;
//        }
//        else
//        {
//            HAL_UARTEx_ReceiveToIdle_DMA(&huart7, rx2_buff, BUFF_REMOTER_SIZE * 2); // 接收完毕后重启
//            memset(rx2_buff, 0, BUFF_REMOTER_SIZE * 2);
//        }
//    }
//}

//void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
//{
//    if (huart->Instance == UART5)
//    {
//        HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_RC_RECEIVE_SIZE * 2); // 接收发生错误后重启
//        memset(rx_buff, 0, BUFF_RC_RECEIVE_SIZE);                                 // 清除接收缓存
//    }
//}
