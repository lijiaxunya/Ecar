/**
  ******************************************************************************
  * @file    MPU6050.h
  * @brief   MPU6050传感器头文件
  * @details 定义MPU6050相关函数和变量声明
  ******************************************************************************
  */

#ifndef __MPU6050_H
#define __MPU6050_H

#include "headfile.h"

/* 外部变量声明 */
extern uint16_t count, num;

/* 函数声明 */
void MPU6050_Init(void);
void MPU6050_getdate(void);
void Get_Yaw(void);

#endif
