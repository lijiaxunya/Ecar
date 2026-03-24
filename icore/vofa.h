/**
  ******************************************************************************
  * @file    vofa.h
  * @brief   Vofa+ 上位机通信头文件
  * @details 定义串口通信相关函数和变量
  ******************************************************************************
  */

#ifndef __vofa_H_
#define __vofa_H_

#include "headfile.h"
#include <stdio.h>
#include <string.h>

/* 函数声明 */
int fputc(int ch, FILE *f);
void USART_PID_Angle(void);
float Get_Data(void);

/* 外部变量声明 */
extern uint8_t receiveData[50];
extern int vt;

#endif
