
#ifndef FILTER_H_
#define FILTER_H_

#include "stm32h7xx.h"
#include "main.h"
#include "cmsis_os.h"

/*-------------------------普通滤波器---------------------------*/
/*-----------------------------------------------------------*/
#define MAF_MAXSIZE 100
#define MIDF_MAXSIZE 100
#define MAF_ANTI_TOP_MAXSIZE 1000

//滑动平均滤波器
typedef struct
{
  float num[MAF_MAXSIZE];
  uint8_t lenth;
  uint8_t pot; //当前位置
  float total_value;
  float aver_value;

} moving_average_filter_t;	//最大设置MAF_MaxSize个

//滑动平均Pro滤波器
typedef struct
{
  float num[MAF_ANTI_TOP_MAXSIZE];
  uint16_t lenth;
  uint16_t pot;	//当前位置
  float total_value;
  float aver_value;

  float max;
  float min;
} maf_anti_top_t;	//最大设置MAF_MaxSize个

//索引数组负责记录数据进入数据窗口时pot是第几号
//提供删除数据的索引
//中值滤波器
typedef struct
{
  float data_num[MIDF_MAXSIZE];	//数值数组
  int data_index_num[MIDF_MAXSIZE];
  uint8_t lenth;

  uint8_t index_pot;	//始终指向下一个要删除的pot
  float median_data;

} median_filter_t;	//最大设置MAF_MaxSize个

//低通滤波器
typedef struct
{
  float last;
  float now;
  float threshold;
  float output;
  uint8_t high_flag;	//加了一个跳变时指示的flag
} low_pass_filter_t;

/************外部变量滤波器**************/
extern moving_average_filter_t KEY_W, KEY_A, KEY_S, KEY_D;
extern moving_average_filter_t MOUSE_X, MOUSE_Y;

extern maf_anti_top_t Absolute_yaw_angle_raw, Absolute_pitch_angle_raw,
    Absolute_distance_raw;

//滑动滤波器对应的操作函数
void Average_Add(moving_average_filter_t *Aver, float add_data);
float Average_Get(moving_average_filter_t *Aver, uint16_t pre);	//获取前n次的数据
void Average_Init(moving_average_filter_t *Aver, uint8_t lenth);
void Average_Clear(moving_average_filter_t *Aver);
void Average_Fill(moving_average_filter_t *Aver, float temp);	//往滑动滤波填充某个值

//反向最大值滤波器
void MAF_ANTI_TOP_add(maf_anti_top_t *Aver, float add_data);
float MAF_ANTI_TOP_get(maf_anti_top_t *Aver, uint16_t pre);	//获取前n次的数据
void MAF_ANTI_TOP_init(maf_anti_top_t *Aver, uint16_t lenth);
void MAF_ANTI_TOP_clear(maf_anti_top_t *Aver);

//中值滤波器对应的操作函数
void Median_Add(median_filter_t *Median, float add_data);
float Median_Get(median_filter_t *Median, uint16_t pre);	//获取前n次的数据
void Median_Init(median_filter_t *Median, uint8_t lenth);
void Median_Clear(median_filter_t *Median);

//低通滤波器对应的操作函数
void LPF_Init(low_pass_filter_t *LPF, float threshold);
float LPF_Add(low_pass_filter_t *LPF, float input_data);
void LPF_Clear(low_pass_filter_t *LPF);
/*-------------------------普通滤波器---------------------------*/
/*-----------------------------------------------------------*/

///*-----------------------MahonyAHRS滤波器----------------------*/
///*-----------------------------------------------------------*/
////比例项用于控制传感器的“可信度”，积分项用于消除静态误差。
////Kp越大，意味着通过加速度计得到误差后补偿越显著，即是越信任加速度计。
////反之 Kp越小时，加速度计对陀螺仪的补偿作用越弱，也就越信任陀螺仪。
////而积分项则用于消除角速度测量值中的有偏噪声，故对于经过零篇矫正的角速度测量值，一般选取很小的Ki。
////最后将补偿值补偿给角速度测量值，带入四元数微分方程中即可更新当前四元数。
//typedef struct
//{
//  float x;
//  float y;
//  float z;
//} axis_3f_t;

//typedef struct MAHONY_FILTER_t
//{
//  // 输入参数
//  float Kp, Ki;         // 比例和积分增益
//  float dt;             // 采样时间间隔
//  axis_3f_t gyro, acc;	// 陀螺仪和加速度计数据
//
//  // 过程参数
//  float ex_intergral, ey_intergral, ez_intergral;    // 积分误差累计
//  float q0, q1, q2, q3;		// 四元数
//  float rotation_matrix[3][3];  // 旋转矩阵
//
//  // 输出参数
//  float pitch, roll, yaw;       // 姿态角：俯仰角，滚转角，偏航角
//
//  // 函数指针
//  void (*Mahony_Filter_Init)(struct MAHONY_FILTER_t *mahony_filter,
//		      float Kp,
//		      float Ki,
//		      float dt);
//  void (*Mahony_Filter_Input)(struct MAHONY_FILTER_t *mahony_filter,
//		       axis_3f_t gyro,
//		       axis_3f_t acc);
//  void (*Mahony_Filter_Update)(struct MAHONY_FILTER_t *mahony_filter);
//  void (*Mahony_Filter_Output)(struct MAHONY_FILTER_t *mahony_filter);
//  void (*Mahony_Filter_RotationMatrix_Update)(struct MAHONY_FILTER_t *mahony_filter);
//} mahony_filter_t;
//
//// 函数声明
//void Mahony_Filter_Init(mahony_filter_t *mahony_filter, float Kp, float Ki, float dt); // 初始化函数
//void Mahony_Filter_Input(mahony_filter_t *mahony_filter, axis_3f_t gyro, axis_3f_t acc); // 输入数据函数
//void Mahony_Filter_Update(mahony_filter_t *mahony_filter);                   // 更新滤波器函数
//void Mahony_Filter_Output(mahony_filter_t *mahony_filter);                   // 输出姿态角函数
//void Mahony_Filter_RotationMatrix_Update(mahony_filter_t *mahony_filter);
///*-----------------------MahonyAHRS滤波器----------------------*/
///*-----------------------------------------------------------*/

#endif /* FILTER_H_ */
