/**
  ******************************************************************************
  * @file    headfile.h
  * @brief   全局头文件
  * @details 包含所有模块的头文件和全局变量声明
  ******************************************************************************
  */

#ifndef __headfile_H_
#define __headfile_H_

/* 系统头文件 */
#include "main.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

/* HAL库头文件 */
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "dma.h"

/* 应用层头文件 */
#include "OLED.h"
#include "vofa.h"
#include "mpu6050.h"
#include "jy60.h"
#include "wit_c_sdk.h"
#include "REG.h"
#include "pid.h"
#include "key.h"
#include "motor.h"
#include "gray_track.h"
#include "encoder.h"

/* ========== 全局变量声明 ========== */

/* 距离和编码器变量 */
extern int distanceA;           /* 左轮累计距离（编码器脉冲数） */
extern int distanceB;           /* 右轮累计距离（编码器脉冲数） */
extern int Encoder_cntB;        /* 右轮编码器当前计数 */
extern int Encoder_cntA;        /* 左轮编码器当前计数 */

/* 传感器数据变量 */
extern int16_t Ax, Gx, Ay, Gy, Az, Gz;              /* MPU6050原始数据 */
extern float roll_a, pitch_a, yaw_g;                /* 加速度计算的角度 */
extern float roll_g, pitch_g, yaw;                  /* 陀螺仪积分角度 */
extern float roll, pitch;                           /* 融合后的角度 */

/* 按键和控制变量 */
extern key_str key[2];          /* 按键结构体数组 */
extern uint8_t i;               /* 循环计数变量 */
extern uint8_t Tcount;          /* 定时计数 */
extern uint8_t mode;            /* 运行模式：1-4 */
extern uint8_t state;           /* 运行状态：0-停止, 1-运行 */

/* 调试和通信变量 */
extern int vt;                  /* 调试用变量 */
extern _Bool stopsend;          /* 停止发送标志 */

#endif
