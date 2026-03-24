/**
  ******************************************************************************
  * @file    OLED.h
  * @brief   OLED显示屏头文件
  * @details 定义OLED显示相关函数声明
  ******************************************************************************
  */

#ifndef __OLED_H
#define __OLED_H

#include "stm32f1xx_hal.h"
#include "OLED_Font.h"

/* 引脚配置宏 */
#define OLED_W_SCL(x)		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, (GPIO_PinState)(x))
#define OLED_W_SDA(x)		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, (GPIO_PinState)(x))

/* I2C通信函数 */
void OLED_I2C_Init(void);
void OLED_I2C_Start(void);
void OLED_I2C_Stop(void);
void OLED_I2C_SendByte(uint8_t Byte);

/* OLED基础操作函数 */
void OLED_WriteCommand(uint8_t Command);
void OLED_WriteData(uint8_t Data);
void OLED_SetCursor(uint8_t Y, uint8_t X);

/* OLED显示函数 */
void OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String);
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

#endif
