/**
  ******************************************************************************
  * @file    motor.h
  * @brief   电机驱动控制头文件
  * @details 定义电机控制相关函数声明
  ******************************************************************************
  */

#ifndef __motor_H_
#define __motor_H_

#include "headfile.h"

/* 外部变量声明 */
extern uint8_t motor_stop_flag;      /* 电机停止标志，1=立即停止，0=运行 */
extern uint8_t motor_smooth_stop;    /* 平滑停止标志，1=平滑减速到0，0=正常运行 */

/* 函数声明 */
void motor_target_set(int dutyA, int dutyB);
void motor_target_set2(int dutyA, int dutyB);
void motor_target_set3(int dutyA, int dutyB);
void motor_target_set4(int dutyA, int dutyB);

void motorA_duty(int duty);
void motorB_duty(int duty);

void A_go(void);
void B_go(void);
void A_back(void);
void B_back(void);

void Motor_init(void);
void B_stop(void);
void A_stop(void);
void stop(void);
void stop2(void);
void motor_release(void);

#endif
