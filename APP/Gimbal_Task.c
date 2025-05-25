#include "gimbal_task.h"

#include "Chassis_Leg_Task.h"
#include "INS_task.h"

#include "usbd_cdc_if.h"

float gimbal_motor_tar_pos[2] = {0};
float gimbal_motor_tar_pos_vision[2] = {0};
pc_tx_communicate_t pc_tx_communicate;
pc_rx_communicate_t pc_rx_communicate;
uint8_t rx_buf[sizeof(pc_rx_communicate)] = {0};

osThreadId_t gimbal_task_handel;

void Gimbal_Init(void)
{
	osThreadAttr_t attr = {
			.name = "Gimbal_Task" ,
			.stack_size = 128 * 8 ,
			.priority = (osPriority_t) osPriorityRealtime7 , };
	gimbal_task_handel = osThreadNew(Gimbal_Task, NULL, &attr);
}

uint32_t gimbal_diff;

void Gimbal_Task(void *argument)
{
    /* USER CODE BEGIN gimbal_task */
    while (INS.ins_flag == 0)
    {
        osDelay(1);
    }
	
	joint_motor_init( &chassis_move.joint_motor[4], 4, MIT_MODE ); // ????id?4
	joint_motor_init( &chassis_move.joint_motor[5], 5, MIT_MODE ); // ????id?5

	//	set_zero_point(&hfdcan1, chassis_move . joint_motor[4] . para . id, chassis_move . joint_motor[4] . mode);
	//	set_zero_point(&hfdcan1, chassis_move . joint_motor[5] . para . id, chassis_move . joint_motor[5] . mode);
//	for( int j = 0; j < 10; j++ )
//	{
//		DM_Motor_ENABLE( &hfdcan1, chassis_move.joint_motor[4].para.id, chassis_move.joint_motor[4].mode );
//	}
//	osDelay( 200 );
//	for( int j = 0; j < 10; j++ )
//	{
//		DM_Motor_ENABLE( &hfdcan1, chassis_move.joint_motor[5].para.id, chassis_move.joint_motor[5].mode );
//	}
	
    gimbal_motor_tar_pos[0] = 0;
    gimbal_motor_tar_pos[1] = 0;
    pc_tx_communicate.header = 0x5A;
    gimbal_motor_tar_pos[0] = chassis_move.joint_motor[4].para.pos;
    gimbal_motor_tar_pos[1] = chassis_move.joint_motor[5].para.pos;
	
	uint32_t time = osKernelGetTickCount();
    /* Infinite loop */
    for (;;)
    {
        pc_tx_communicate.imu_roll = INS.Roll;
        pc_tx_communicate.imu_pitch = INS.Pitch;
        pc_tx_communicate.imu_yaw = INS.Yaw;
        pc_tx_communicate.motor_pitch = chassis_move.joint_motor[5].para.pos;
        pc_tx_communicate.motor_yaw = chassis_move.joint_motor[4].para.pos;
		
        Append_CRC16_Check_Sum((uint8_t *)&pc_tx_communicate, sizeof(pc_tx_communicate));
        CDC_Transmit_HS((uint8_t *)&pc_tx_communicate, sizeof(pc_tx_communicate));

        if (Verify_CRC16_Check_Sum(rx_buf, sizeof(pc_rx_communicate)))
        {
            memcpy(&pc_rx_communicate, rx_buf, sizeof(pc_rx_communicate));
        }
//		if (chassis_move . start_flag) {
//			DM_MIT_Control (&hfdcan1, chassis_move . joint_motor[4] . para . id, gimbal_motor_tar_pos[0], 0.1f, 4.0f, 0.5f,
//			          0.0f);
//			DM_MIT_Control (&hfdcan1, chassis_move . joint_motor[5] . para . id, gimbal_motor_tar_pos[1], 0.1f, 4.0f, 0.5f,
//			          0.0f);//chassis_left_leg.torque_set[1]
//		}
//		else {
//			DM_MIT_Control (&hfdcan1, chassis_move . joint_motor[4] . para . id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
//			DM_MIT_Control (&hfdcan1, chassis_move . joint_motor[5] . para . id, 0.0f, 0.0f, 0.0f, 0.0f,
//			          0.0f);//chassis_left_leg.torque_set[1]
//		}
		
		vofa_send_indefinite_len_data(data_view,DATA_VIEW_SEND_LEN);
		
		gimbal_diff = osKernelGetTickCount() - time;
		time = osKernelGetTickCount();
		osDelayUntil(time + GIMBAL_TASK_PERIOD);
    }
    /* USER CODE END gimbal_task */
}

//volatile uint16_t  varl=0;
//volatile uint16_t  var_Exp=0;
//volatile uint16_t  global_time;
//char snum[7];
//volatile uint16_t  shorttt=0;
//
//char gprmcStr[7]="$GPRMC,";
//int chckNum=0;
//char chckNumChar[2];
//
//int ss=0;
//int mm=0;
//int hh=0;
//
//unsigned char result;
//int i;
//int checkNum(const char *gprmcContext)
//{
//	if (gprmcContext == NULL)
//	{
//		return -1;
//	}
//
//	result = gprmcContext[1];
//
//	for (i = 2; gprmcContext[i] != '*' && gprmcContext[i] != '\0'; i++)
//	{
//		result ^= gprmcContext[i];
//	}
//
//	if (gprmcContext[i] != '*')
//	{
//		printf("No '*' found in the string.\n");
//		return -1;
//	}
//
//	//printf("Final result before returning: %02X\n", result);
//	return result;
//}
//
//char value_1[100]="";
//char value_2[100]="";
//char value_time[10]="";
//
//char test[100]="$GPRMC,004015,A,2812.0498,N,11313.1361,E,0.0,180.0,150122,3.9,W,A*";
//void TIM3_IRQHandler(void)
//{
//
//
//	if (TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET)
//	{
//		TIM_ClearITPendingBit(TIM3, TIM_IT_Update  );
//		LED1=!LED1;
//		TIM2->CNT=TIM2->ARR/2;
//
//		PCout(13)=0;
//	}
//
//
//	//global_time++;
//	//shorttt=0;
//	//sprintf(snum, "%06d", global_time);
//	//snum[6]=0;
//	//printf("$GPRMC,");
//	//printf(snum);
//	//printf(".00,A,2237.496474,N,11356.089515,E,0.0,225.5,310518,2.3,W,A*23\n");
//
//
//
//	//************************************* add *********************************************
//	//UTCtime format: hhmmss
//
//	if(ss<59){
//		ss++;
//	}else{
//		ss=0;
//		if(mm<59){
//			mm++;
//		}else{
//			mm=0;
//			if(hh<23){
//				hh++;
//			}else{
//				hh=0;
//			}
//		}
//	}
//
//	sprintf(value_2, "%s%02d%02d%02d%s", gprmcStr, hh, mm, ss, ".00,A,2237.496474,N,11356.089515,E,0.0,225.5,230520,2.3,W,A*");
//	strcpy(value_1,value_2);
//	chckNum =checkNum(value_1);
//	sprintf(chckNumChar, "%02X", chckNum);
//	printf("%s", value_2);
//	printf("%s\n", chckNumChar);
//
//
//}
