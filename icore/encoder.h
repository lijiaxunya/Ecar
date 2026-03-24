/**
  ******************************************************************************
  * @file    encoder.h
  * @brief   编码器读取头文件
  * @details 定义编码器索引枚举和函数声明
  ******************************************************************************
  */

#ifndef __encoder_H__
#define __encoder_H__

#include "headfile.h"

/* 外部变量声明 */
extern int Encoder_cntB;
extern int Encoder_cntA;

/**
  * @brief  编码器索引枚举
  */
typedef enum
{
    ENCODER_A,  /* 编码器A（左轮） */
    ENCODER_B,  /* 编码器B（右轮） */
} encoder_index_enum;

/* 函数声明 */
int Read_encoder(encoder_index_enum encoder_n);
void Encoder_init(void);

#endif
