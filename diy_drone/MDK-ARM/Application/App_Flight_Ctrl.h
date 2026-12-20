#ifndef __APP_FLIGHT_CTRL_H__
#define __APP_FLIGHT_CTRL_H__

#include "Int_MPU6050.h"
#include "Com_debug.h"
#include "Com_Filter.h"
#include "Com_IMU.h"
#include "Com_PID.h"
#include "Com_tool.h"
#include "Int_Motor.h"
#include "Int_VL53L1X.h"
#include "Int_PMW3901.h"
#include <math.h>

#define LOW_PASS_WEIGHT             0.15f
#define DT                          0.006f

#define PI                          3.141592653f
#define DEG_TO_RAD                  (PI/180.0f)
#define RAD_TO_DEG                  (180.0f/PI)

/**
 * @brief 初始化飞行控制相关的模块
 */
void App_Flight_Ctrl_Init(void);

/**
 * @brief 解算陀螺仪数据，获取欧拉角
 */
void App_Flight_Ctrl_Get_Euler_Angle(void);

/**
 * @brief PID控制，根据欧拉角计算出PID目标值
 */
void App_Flight_Ctrl_PID_MPU6050(void);

/**
 * @brief PID控制，根据VL53LX激光测距计算出PID目标值
 */
void App_Flight_Ctrl_PID_VL53LX(void);

/**
 * @brief 悬停姿态PID控制
 */
void App_Flight_Ctrl_PID_Hover(void);

/**
 * @brief 电机控制
 */
void App_Flight_Ctrl_Motor(void);

#endif // __APP_FLIGHT_CTRL_H__
