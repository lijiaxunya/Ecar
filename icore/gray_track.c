/**
  ******************************************************************************
  * @file    gray_track.c
  * @brief   灰度传感器循迹模块
  * @details 实现基于灰度传感器的循迹算法，包括左循迹和右循迹
  ******************************************************************************
  */

#include "headfile.h"

/**
  * @brief  右循迹函数
  * @note   根据灰度传感器状态控制小车向右循迹
  *         传感器布局：R3 R2 R1 M L1 L2 L3
  *         当检测到黑线时，调整左右电机速度差实现转向
  * @retval 无
  */
void track_R(void)
{
    /* 中间传感器检测到黑线，直行 */
    if((M_state == 0) || (L1_state == 0 && L2_state != 0) || (R1_state == 0 && R2_state != 0))
    {
        motor_target_set(8, 20);
    }
    /* 左侧传感器检测到黑线，向右转 */
    else if((L2_state == 0 && L1_state == 0) || (L2_state == 0 && L3_state != 0))
    {
        motor_target_set(8, 23);
    }
    else if((L2_state == 0 && L3_state == 0))
    {
        motor_target_set(8, 26);
    }
    else if(L3_state == 0 && L2_state != 0)
    {
        motor_target_set(6, 26);
    }
    /* 右侧传感器检测到黑线，向左转 */
    else if((R2_state == 0 && R1_state == 0) || (R2_state == 0 && R3_state != 0))
    {
        motor_target_set(11, 20);
    }
    else if((R2_state == 0 && R3_state == 0))
    {
        motor_target_set(14, 20);
    }
    else if(R3_state == 0 && R2_state != 0)
    {
        motor_target_set(16, 20);
    }
}

/**
  * @brief  左循迹函数
  * @note   根据灰度传感器状态控制小车向左循迹
  *         传感器布局：R3 R2 R1 M L1 L2 L3
  * @retval 无
  */
void track_L(void)
{
    /* 中间传感器检测到黑线，直行 */
    if((M_state == 0) || (L1_state == 0 && L2_state != 0) || (R1_state == 0 && R2_state != 0))
    {
        motor_target_set(20, 8);
    }
    /* 右侧传感器检测到黑线，向左转 */
    else if((R2_state == 0 && R1_state == 0) || (R2_state == 0 && R3_state != 0))
    {
        motor_target_set(23, 8);
    }
    else if((R2_state == 0 && R3_state == 0))
    {
        motor_target_set(26, 8);
    }
    else if(R3_state == 0 && R2_state != 0)
    {
        motor_target_set(26, 6);
    }
    /* 左侧传感器检测到黑线，向右转 */
    else if((L2_state == 0 && L1_state == 0) || (L2_state == 0 && L3_state != 0))
    {
        motor_target_set(20, 11);
    }
    else if((L2_state == 0 && L3_state == 0))
    {
        motor_target_set(20, 14);
    }
    else if(L3_state == 0 && L2_state != 0)
    {
        motor_target_set(16, 16);
    }
}

/**
  * @brief  读取指定通道的灰度传感器状态
  * @param  channel: 通道号（1-7）
  *         1: R3, 2: R2, 3: R1, 4: M, 5: L1, 6: L2, 7: L3
  * @note   返回指定通道的数字值（0或1）
  *         0: 检测到黑线, 1: 未检测到黑线（白底）
  * @retval 传感器状态（0或1）
  */
unsigned char digtal(unsigned char channel)
{
    uint8_t value = 0;
    switch(channel)
    {
        case 1:  /* R3 */
            if(HAL_GPIO_ReadPin(R3_GPIO_Port, R3_Pin) == GPIO_PIN_SET) value = 0;
            else value = 1;
            break;
        case 2:  /* R2 */
            if(HAL_GPIO_ReadPin(R2_GPIO_Port, R2_Pin) == GPIO_PIN_SET) value = 0;
            else value = 1;
            break;
        case 3:  /* R1 */
            if(HAL_GPIO_ReadPin(R1_GPIO_Port, R1_Pin) == GPIO_PIN_SET) value = 0;
            else value = 1;
            break;
        case 4:  /* M */
            if(HAL_GPIO_ReadPin(M_GPIO_Port, M_Pin) == GPIO_PIN_SET) value = 0;
            else value = 1;
            break;
        case 5:  /* L1 */
            if(HAL_GPIO_ReadPin(L1_GPIO_Port, L1_Pin) == GPIO_PIN_SET) value = 0;
            else value = 1;
            break;
        case 6:  /* L2 */
            if(HAL_GPIO_ReadPin(L2_GPIO_Port, L2_Pin) == GPIO_PIN_SET) value = 0;
            else value = 1;
            break;
        case 7:  /* L3 */
            if(HAL_GPIO_ReadPin(L3_GPIO_Port, L3_Pin) == GPIO_PIN_SET) value = 0;
            else value = 1;
            break;
        default:
            value = 1;
            break;
    }
    return value;
}
