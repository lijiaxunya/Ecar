/**
  ******************************************************************************
  * @file    encoder.c
  * @brief   编码器读取模块
  * @details 实现编码器脉冲计数读取和初始化
  ******************************************************************************
  */

#include "encoder.h"

/**
  * @brief  读取编码器脉冲数
  * @param  encoder_n: 编码器索引，ENCODER_A 或 ENCODER_B
  * @note   读取一个时间周期内的编码器脉冲数，并清零计数器
  *         当计数值异常大时（>=10000），进行溢出处理
  * @retval 编码器脉冲数（带符号，正负表示方向）
  */
int Read_encoder(encoder_index_enum encoder_n)
{
    int encoder_data = 0;

    switch(encoder_n)
    {
        /* 根据编码器索引读取对应定时器的计数值 */
        case ENCODER_A:
            encoder_data = __HAL_TIM_GetCounter(&htim4);
            __HAL_TIM_SET_COUNTER(&htim4, 0);   /* 清零计数器 */
            break;
        case ENCODER_B:
            encoder_data = __HAL_TIM_GetCounter(&htim2);
            __HAL_TIM_SET_COUNTER(&htim2, 0);   /* 清零计数器 */
            break;
    }

    /* 处理计数器溢出（向上/向下溢出） */
    if(encoder_data >= 10000)
    {
        encoder_data = encoder_data - 30000;
    }

    return encoder_data;
}

/**
  * @brief  编码器初始化
  * @note   启动TIM2和TIM4的编码器模式
  * @retval 无
  */
void Encoder_init(void)
{
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
}
