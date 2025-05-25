#include "filter.h"

/*-------------------------普通滤波器---------------------------*/
/*-----------------------------------------------------------*/
moving_average_filter_t Vision_y_speed;
moving_average_filter_t Vision_p_speed;
moving_average_filter_t Vision_y_angle;
moving_average_filter_t Vision_p_angle;

moving_average_filter_t KEY_W, KEY_A, KEY_S, KEY_D;
moving_average_filter_t MOUSE_X, MOUSE_Y;

maf_anti_top_t Absolute_yaw_angle_raw, Absolute_pitch_angle_raw,
    Absolute_distance_raw;

/**
 * @brief    Average_Add
 * @note    滑动平均滤波器进入队列，先进先出
 * @param  None
 * @retval None
 * @author  RobotPilots
 */
void Average_Add(moving_average_filter_t *Aver, float add_data)
{

  Aver->total_value -= Aver->num[Aver->pot];
  Aver->total_value += add_data;

  Aver->num[Aver->pot] = add_data;

  Aver->aver_value = ((Aver->total_value) / (Aver->lenth));
  Aver->pot++;

  if (Aver->pot == Aver->lenth)
  {
    Aver->pot = 0;
  }
}

/**
 * @brief    Average_Get
 * @note    获取第前pre次的数据，如果超出数组长度则取记录的最早的数据
 * @param  None
 * @retval None
 * @author  RobotPilots
 */
float Average_Get(moving_average_filter_t *Aver, uint16_t pre)
{
  float member;
  uint8_t temp;

  if (Aver->pot != 0)
  {
    temp = Aver->pot - 1;
  }
  else
  {
    temp = Aver->lenth - 1;
  }

  if (pre > Aver->lenth)
    pre = pre % Aver->lenth;

  if (pre > temp)
  {
    pre = Aver->lenth + temp - pre;
  }
  else
  {
    pre = temp - pre;
  }

  member = Aver->num[pre];

  return member;
}

/**
 * @brief    Average_Init
 * @note    滑动滤波器初始化，设置长度
 * @param  None
 * @retval None
 * @author  RobotPilots
 */
void Average_Init(moving_average_filter_t *Aver, uint8_t lenth)
{
  uint16_t i;

  for (i = 0; i < MAF_MAXSIZE; i++)
    Aver->num[i] = 0;

  if (lenth > MAF_MAXSIZE)
  {
    lenth = MAF_MAXSIZE;
  }

  Aver->lenth = lenth;
  Aver->pot = 0;
  Aver->aver_value = 0;
  Aver->total_value = 0;
}

/**
 * @brief    Average_Clear
 * @note    滑动滤波器清空
 * @param  None
 * @retval None
 * @author  RobotPilots
 */
void Average_Clear(moving_average_filter_t *Aver)
{
  uint16_t i;

  for (i = 0; i < MAF_MAXSIZE; i++)
    Aver->num[i] = 0;

  Aver->pot = 0;
  Aver->aver_value = 0;
  Aver->total_value = 0;
}

/**
 * @brief    Average_Fill
 * @note    滑动滤波器填充某个值
 * @param  None
 * @retval None
 * @author  RobotPilots
 */
void Average_Fill(moving_average_filter_t *Aver, float temp)
{
  uint16_t i;

  for (i = 0; i < (Aver->lenth); i++)
    Aver->num[i] = temp;

  Aver->pot = 0;
  Aver->aver_value = temp;
  Aver->total_value = temp * (Aver->lenth);
}

void MAF_ANTI_TOP_add(maf_anti_top_t *Aver, float add_data)
{

  Aver->total_value -= Aver->num[Aver->pot];
  Aver->total_value += add_data;

  Aver->num[Aver->pot] = add_data;

  Aver->aver_value = (Aver->total_value) / (Aver->lenth);
  Aver->pot++;

  if (Aver->pot == Aver->lenth)
  {
    Aver->pot = 0;
  }

}

float MAF_ANTI_TOP_get(maf_anti_top_t *Aver, uint16_t pre) //获取前n次的数据
{
  float member;

  if (pre > Aver->lenth)
    pre = pre % Aver->lenth;

  if (pre > Aver->pot)
  {
    pre = Aver->lenth + Aver->pot - pre;
  }
  else
  {
    pre = Aver->pot - pre;
  }

  member = Aver->num[pre];

  return member;
}

void MAF_ANTI_TOP_init(maf_anti_top_t *Aver, uint16_t lenth)
{
  uint16_t i;

  for (i = 0; i < MAF_ANTI_TOP_MAXSIZE; i++)
  {
    Aver->num[i] = 0;
  }

  if (lenth > MAF_ANTI_TOP_MAXSIZE)
  {
    lenth = MAF_ANTI_TOP_MAXSIZE;
  }

  Aver->lenth = lenth;
  Aver->pot = 0;
  Aver->aver_value = 0;
  Aver->total_value = 0;

}

void MAF_ANTI_TOP_clear(maf_anti_top_t *Aver)
{
  uint16_t i;

  for (i = 0; i < MAF_ANTI_TOP_MAXSIZE; i++)
  {
    Aver->num[i] = 0;
  }

  Aver->pot = 0;
  Aver->aver_value = 0;
  Aver->total_value = 0;
}

//add_data的索引与index_pot绑定
void Median_Add(median_filter_t *Median, float add_data)
{
  if (Median->lenth <= 0)
  {
    return;
  }

  uint16_t pot = 0;
  uint16_t data_index_pot;
  float data_temp, index_temp;

  //遍历寻找要删掉的数据,pot最终停留位置就是要删除的数据
  for (pot = 0; pot < Median->lenth; pot++)
  {
    if (Median->data_index_num[pot] == Median->index_pot)
    {
      break;
    }
  }

  Median->data_num[pot] = add_data;

  //从默认有序的数组中进行冒泡排序
  if (Median->data_num[pot + 1] < add_data) //adddata后移
  {
    while (Median->data_num[pot + 1] < add_data && pot < Median->lenth)
    {
      Median->data_num[pot] = Median->data_num[pot + 1];
      Median->data_index_num[pot] = Median->data_index_num[pot + 1];
      pot++;
    }
  }
  else if (Median->data_num[pot - 1] > add_data) //adddata前移
  {
    while (Median->data_num[pot - 1] > add_data && pot > 0)
    {
      Median->data_num[pot] = Median->data_num[pot - 1];
      Median->data_index_num[pot] = Median->data_index_num[pot - 1];
      pot--;
    }
  }

  Median->data_num[pot] = add_data;
  Median->data_index_num[pot] = Median->index_pot;

  Median->index_pot++;
  if (Median->index_pot == Median->lenth)
  {
    Median->index_pot = 0;
  }

  Median->median_data = Median->data_num[Median->lenth / 2];
}

void Median_Init(median_filter_t *Median, uint8_t lenth)
{
  uint16_t i;

  for (i = 0; i < MAF_ANTI_TOP_MAXSIZE; i++)
  {
    Median->data_num[i] = 0;
    Median->data_index_num[i] = i;
  }

  if (lenth > MIDF_MAXSIZE)
  {
    lenth = MIDF_MAXSIZE;
  }

  Median->lenth = lenth;
  Median->index_pot = 0;
  Median->median_data = Median->data_num[Median->lenth / 2];
}

void Median_Clear(median_filter_t *Median)
{
  uint16_t i;

  for (i = 0; i < MAF_ANTI_TOP_MAXSIZE; i++)
  {
    Median->data_num[i] = 0;
    Median->data_index_num[i] = i;
  }

  Median->median_data = Median->data_num[Median->lenth / 2];
  Median->index_pot = 0;
}

/**
 * @brief    LPF_Init
 * @note    LOW_PASS_FILTER Initialize
 * @param  	LPF 低通滤波器的指针
 threshold	低通滤波器的阈值
 * @retval 	none
 * @author  RobotPilots
 */
void LPF_Init(low_pass_filter_t *LPF, float threshold)
{
  LPF->last = 0;
  LPF->now = 0;
  LPF->threshold = threshold;
  LPF->output = 0;
  LPF->high_flag = 0;
}

/**
 * @brief    LPF_Init
 * @note    LOW_PASS_FILTER Initialize
 * @param  	LPF 低通滤波器的指针
 input_data 进入低通滤波的数据
 * @retval 	none
 * @author  RobotPilots
 */
float LPF_Add(low_pass_filter_t *LPF, float input_data)
{
  float err_temp;
  //判断不正常的情况
  if ((user_abs(LPF->last)) > LPF->threshold || (user_abs(LPF->now)) > LPF->threshold)
  {
    if (user_abs(input_data) < LPF->threshold) //如果输入小于阈值，通过
    {
      LPF->now = input_data;
      LPF->last = LPF->now;
      LPF->output = 0;
      LPF->high_flag = 0;
      return 0;
    }
    else
    {
      LPF->now = 0;
      LPF->last = LPF->now;
      LPF->output = 0;
      LPF->high_flag = 0;
      return 0;
    }
  }

  //判断正常的情况
  err_temp = user_abs((input_data - LPF->now));

  if (err_temp < LPF->threshold) //小于阈值
  {
    LPF->last = LPF->now;
    LPF->now = input_data;
    LPF->high_flag = 0;
  }
  else	//大于阈值
  {
    //不做处理
    LPF->high_flag = 1;
  }

  LPF->output = LPF->now;
  return LPF->output;
}

void LPF_Clear(low_pass_filter_t *LPF)
{
  LPF->last = 0;
  LPF->now = 0;
  LPF->output = 0;
  LPF->high_flag = 0;
}
/*-------------------------普通滤波器---------------------------*/
/*-----------------------------------------------------------*/

///*-----------------------MahonyAHRS滤波器----------------------*/
///*-----------------------------------------------------------*/
//mahony_filter_t mahony_filter;
//
///*计算旋转矩阵*/	//大地坐标系 R 转换到机体坐标系 b 的坐标转换矩阵
//void Mahony_Filter_RotationMatrix_Update(mahony_filter_t *mahony_filter)
//{
//  float q1q1 = mahony_filter->q1 * mahony_filter->q1;
//  float q2q2 = mahony_filter->q2 * mahony_filter->q2;
//  float q3q3 = mahony_filter->q3 * mahony_filter->q3;
//
//  float q0q1 = mahony_filter->q0 * mahony_filter->q1;
//  float q0q2 = mahony_filter->q0 * mahony_filter->q2;
//  float q0q3 = mahony_filter->q0 * mahony_filter->q3;
//  float q1q2 = mahony_filter->q1 * mahony_filter->q2;
//  float q1q3 = mahony_filter->q1 * mahony_filter->q3;
//  float q2q3 = mahony_filter->q2 * mahony_filter->q3;
//
//  mahony_filter->rotation_matrix[0][0] = 1.0f - 2.0f * q2q2 - 2.0f * q3q3;
//  mahony_filter->rotation_matrix[0][1] = 2.0f * (q1q2 - q0q3);
//  mahony_filter->rotation_matrix[0][2] = 2.0f * (q1q3 + q0q2);
//
//  mahony_filter->rotation_matrix[1][0] = 2.0f * (q1q2 + q0q3);
//  mahony_filter->rotation_matrix[1][1] = 1.0f - 2.0f * q1q1 - 2.0f * q3q3;
//  mahony_filter->rotation_matrix[1][2] = 2.0f * (q2q3 - q0q1);
//
//  mahony_filter->rotation_matrix[2][0] = 2.0f * (q1q3 - q0q2);
//  mahony_filter->rotation_matrix[2][1] = 2.0f * (q2q3 + q0q1);
//  mahony_filter->rotation_matrix[2][2] = 1.0f - 2.0f * q1q1 - 2.0f * q2q2;
//}
//
//// 将陀螺仪和加速度计的输入值赋予滤波器结构体
//void Mahony_Filter_Input(mahony_filter_t *mahony_filter, axis_3f_t gyro, axis_3f_t acc)
//{
//  mahony_filter->gyro = gyro;
//  mahony_filter->acc = acc;
//}
//
//// 使用Mahony算法更新滤波器状态
//void Mahony_Filter_Update(mahony_filter_t *mahony_filter)
//{
//  float normalise;
//  float ex, ey, ez;
//
//  /*角速度，度转弧度*/
////    mahony_filter->gyro.x *= DEG2RAD;        /* 度转弧度 */
////    mahony_filter->gyro.y *= DEG2RAD;
////    mahony_filter->gyro.z *= DEG2RAD;;
//  /*单位化加速计测量值*/
//  normalise = sqrt(mahony_filter->acc.x * mahony_filter->acc.x + mahony_filter->acc.y * mahony_filter->acc.y + mahony_filter->acc.z * mahony_filter->acc.z);
//
//  mahony_filter->acc.x = mahony_filter->acc.x / normalise;
//  mahony_filter->acc.y = mahony_filter->acc.y / normalise;
//  mahony_filter->acc.z = mahony_filter->acc.z / normalise;
//
//  /*加速计读取的方向与重力加速计方向的差值，用向量叉乘计算*/
//  //vx=mahony_filter->rotation_matrix[2][0]=2.0f * (q1q3 + -q0q2)
//  //vy=mahony_filter->rotation_matrix[2][1]=2.0f * (q2q3 - -q0q1)
//  //vz=mahony_filter->rotation_matrix[2][2]=1.0f - 2.0f * q1q1 - 2.0f * q2q2
//  ex = (mahony_filter->acc.y * mahony_filter->rotation_matrix[2][2] - mahony_filter->acc.z * mahony_filter->rotation_matrix[2][1]);
//  ey = (mahony_filter->acc.z * mahony_filter->rotation_matrix[2][0] - mahony_filter->acc.x * mahony_filter->rotation_matrix[2][2]);
//  ez = (mahony_filter->acc.x * mahony_filter->rotation_matrix[2][1] - mahony_filter->acc.y * mahony_filter->rotation_matrix[2][0]);
//
//  /*误差累计，与积分常数相乘*/
//  mahony_filter->ex_intergral += mahony_filter->Ki * ex * mahony_filter->dt;
//  mahony_filter->ey_intergral += mahony_filter->Ki * ey * mahony_filter->dt;
//  mahony_filter->ez_intergral += mahony_filter->Ki * ez * mahony_filter->dt;
//
//  /*用叉积误差来做PI修正陀螺零偏，即抵消陀螺读数中的偏移量*/
//  mahony_filter->gyro.x += mahony_filter->Kp * ex + mahony_filter->ex_intergral;
//  mahony_filter->gyro.y += mahony_filter->Kp * ey + mahony_filter->ey_intergral;
//  mahony_filter->gyro.z += mahony_filter->Kp * ez + mahony_filter->ez_intergral;
//
//  /* 一阶近似算法，四元数运动学方程的离散化形式和积分 */
//  float q0Last = mahony_filter->q0;
//  float q1Last = mahony_filter->q1;
//  float q2Last = mahony_filter->q2;
//  float q3Last = mahony_filter->q3;
//  float halfT = mahony_filter->dt * 0.5f;
//  mahony_filter->q0 += (-q1Last * mahony_filter->gyro.x - q2Last * mahony_filter->gyro.y - q3Last * mahony_filter->gyro.z) * halfT;
//  mahony_filter->q1 += (q0Last * mahony_filter->gyro.x + q2Last * mahony_filter->gyro.z - q3Last * mahony_filter->gyro.y) * halfT;
//  mahony_filter->q2 += (q0Last * mahony_filter->gyro.y - q1Last * mahony_filter->gyro.z + q3Last * mahony_filter->gyro.x) * halfT;
//  mahony_filter->q3 += (q0Last * mahony_filter->gyro.z + q1Last * mahony_filter->gyro.y - q2Last * mahony_filter->gyro.x) * halfT;
//
//  /*单位化四元数*/
//  normalise = sqrt(mahony_filter->q0 * mahony_filter->q0 + mahony_filter->q1 * mahony_filter->q1 + mahony_filter->q2 * mahony_filter->q2 + mahony_filter->q3 * mahony_filter->q3);
//
//  mahony_filter->q0 = mahony_filter->q0 / normalise;
//  mahony_filter->q1 = mahony_filter->q1 / normalise;
//  mahony_filter->q2 = mahony_filter->q2 / normalise;
//  mahony_filter->q3 = mahony_filter->q3 / normalise;
//
//  /*计算旋转矩阵*/
//  mahony_filter->Mahony_Filter_RotationMatrix_Update(mahony_filter);
//}
//
//// 从旋转矩阵中提取姿态角
//void Mahony_Filter_Output(mahony_filter_t *mahony_filter)
//{
//  /*计算roll pitch yaw 欧拉角*/
//  mahony_filter->pitch = -asinf(mahony_filter->rotation_matrix[2][0]);
//  mahony_filter->roll = atan2f(mahony_filter->rotation_matrix[2][1],
//			       mahony_filter->rotation_matrix[2][2]);
//  mahony_filter->yaw = atan2f(mahony_filter->rotation_matrix[1][0],
//			      mahony_filter->rotation_matrix[0][0]);
//}
//
//// 初始化Mahony滤波器的参数和函数指针
//void Mahony_Filter_Init(mahony_filter_t *mahony_filter, float Kp, float Ki, float dt)
//{
//  mahony_filter->Kp = Kp;
//  mahony_filter->Ki = Ki;
//  mahony_filter->dt = dt;
//  mahony_filter->q0 = 1;
//  mahony_filter->Mahony_Filter_Input = Mahony_Filter_Input;
//  mahony_filter->Mahony_Filter_Update = Mahony_Filter_Update;
//  mahony_filter->Mahony_Filter_Output = Mahony_Filter_Output;
//  mahony_filter->Mahony_Filter_RotationMatrix_Update = Mahony_Filter_RotationMatrix_Update;
//}
///*-----------------------MahonyAHRS滤波器----------------------*/
///*-----------------------------------------------------------*/
