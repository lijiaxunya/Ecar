/**
  ******************************************************************************
  * @file    gray_track.h
  * @brief   灰度传感器循迹头文件
  * @details 定义灰度传感器状态宏和函数声明
  ******************************************************************************
  */

#ifndef __gray_track_h_
#define __gray_track_h_

#include "headfile.h"

/* 灰度传感器状态宏定义
 * 传感器布局：R3 R2 R1 M L1 L2 L3
 * 返回值：0-检测到黑线，1-未检测到黑线（白底）
 */
#define R3_state    digtal(1)   /* 最右侧传感器 */
#define R2_state    digtal(2)   /* 右侧传感器2 */
#define R1_state    digtal(3)   /* 右侧传感器1 */
#define M_state     digtal(4)   /* 中间传感器 */
#define L1_state    digtal(5)   /* 左侧传感器1 */
#define L2_state    digtal(6)   /* 左侧传感器2 */
#define L3_state    digtal(7)   /* 最左侧传感器 */

/* 函数声明 */
void gray_init(void);
void track_R(void);
void track_L(void);
uint8_t digtal(unsigned char channel);

#endif
