/**
  ******************************************************************************
  * @file    jy60.h
  * @brief   JY60姿态传感器头文件
  * @details 定义JY60寄存器地址和函数声明
  ******************************************************************************
  */

#ifndef __JY_60_H
#define	__JY_60_H

/* JY60寄存器地址定义 */
#define AX					0x34
#define AY					0x35
#define AZ					0x36
#define GX					0x37
#define GY					0x38
#define GZ					0x39
#define HX					0x3a
#define HY					0x3b
#define HZ					0x3c
#define Roll				0x3d
#define Pitch				0x3e
#define Yaw					0x3f

#include "headfile.h"

/* 外部变量声明 */
extern float fAcc[3], fGyro[3], fAngle[3];
extern float jy60_Yaw;

/* 函数声明 */
void jy60_init(void);
void jy60_read(void);
void jy60_read_Yaw(void);

#endif
