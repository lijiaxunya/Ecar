/**
  ******************************************************************************
  * @file    IT_callback.h
  * @brief   中断回调函数头文件
  * @details 定义定时器和串口中断回调函数
  ******************************************************************************
  */

#ifndef __IT_callback_H__
#define __IT_callback_H__

#include "headfile.h"

/* 函数声明 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);

#endif
