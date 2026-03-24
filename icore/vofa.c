/**
  ******************************************************************************
  * @file    vofa.c
  * @brief   Vofa+ 上位机通信模块
  * @details 实现与Vofa+上位机的数据通信，支持PID参数在线调试
  ******************************************************************************
  */

#include "vofa.h"

/* 全局变量定义 */
int vt;                             /* 调试用变量 */
uint8_t receiveData[50];            /* 串口接收缓冲区 */

/**
  * @brief  重定向printf函数到串口
  * @param  ch: 要发送的字符
  * @param  f: 文件指针
  * @note   使用HAL_UART_Transmit实现printf输出到串口1
  * @retval 发送的字符
  */
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xffff);
    return ch;
}

/**
  * @brief  从接收缓冲区解析浮点数据
  * @note   解析格式："=数值!"，例如"=12.34!"
  *         支持负数和小数
  * @retval 解析得到的浮点数值
  */
float Get_Data(void)
{
    uint8_t data_Start_Num = 0;     /* 数据起始位置 */
    uint8_t data_End_Num = 0;       /* 数据结束位置 */
    uint8_t data_Num = 0;           /* 数据位数 */
    uint8_t minus_Flag = 0;         /* 负数标志 */
    float data_return = 0;          /* 返回的数据 */

    /* 查找等号和感叹号的位置 */
    for(uint8_t i = 0; i < 200; i++)
    {
        if(receiveData[i] == '=')
            data_Start_Num = i + 1; /* +1直接定位到数据起始位 */
        if(receiveData[i] == '!')
        {
            data_End_Num = i - 1;
            break;
        }
    }

    /* 判断是否为负数 */
    if(receiveData[data_Start_Num] == '-')
    {
        data_Start_Num += 1;        /* 后移一位到数值位 */
        minus_Flag = 1;             /* 设置负数标志 */
    }

    data_Num = data_End_Num - data_Start_Num + 1;

    /* 根据数据位数解析 */
    if(data_Num == 4)               /* 数据共4位，如"1.23" */
    {
        data_return = (receiveData[data_Start_Num] - 48) +
                      (receiveData[data_Start_Num + 2] - 48) * 0.1f +
                      (receiveData[data_Start_Num + 3] - 48) * 0.01f;
    }
    else if(data_Num == 5)          /* 数据共5位，如"12.34" */
    {
        data_return = (receiveData[data_Start_Num] - 48) * 10 +
                      (receiveData[data_Start_Num + 1] - 48) +
                      (receiveData[data_Start_Num + 3] - 48) * 0.1f +
                      (receiveData[data_Start_Num + 4] - 48) * 0.01f;
    }
    else if(data_Num == 6)          /* 数据共6位，如"123.45" */
    {
        data_return = (receiveData[data_Start_Num] - 48) * 100 +
                      (receiveData[data_Start_Num + 1] - 48) * 10 +
                      (receiveData[data_Start_Num + 2] - 48) +
                      (receiveData[data_Start_Num + 4] - 48) * 0.1f +
                      (receiveData[data_Start_Num + 5] - 48) * 0.01f;
    }

    /* 如果是负数，取反 */
    if(minus_Flag == 1)
        data_return = -data_return;

    return data_return;
}

/**
  * @brief  串口接收数据处理函数
  * @note   根据接收到的指令修改相应的PID参数
  *         指令格式：
  *         PA=xxx! - 修改角度环P参数
  *         IA=xxx! - 修改角度环I参数
  *         DA=xxx! - 修改角度环D参数
  *         PM=xxx! - 修改电机P参数
  *         IM=xxx! - 修改电机I参数
  *         DM=xxx! - 修改电机D参数
  *         st!     - 切换发送状态
  *         vt=xxx! - 设置vt变量
  *         at=xxx! - 设置角度目标值
  * @retval 无
  */
void USART_PID_Angle(void)
{
    float data_Get = Get_Data();    /* 获取接收到的数值 */

    /* 根据指令前缀执行相应操作 */
    if(receiveData[0] == 'P' && receiveData[1] == 'A')
        angle.p = data_Get / 100;
    else if(receiveData[0] == 'I' && receiveData[1] == 'A')
        angle.i = data_Get / 10000;
    else if(receiveData[0] == 'D' && receiveData[1] == 'A')
        angle.d = data_Get / 100;
    else if(receiveData[0] == 'P' && receiveData[1] == 'M')
    {
        motorA.p = data_Get;
        motorB.p = data_Get;
    }
    else if(receiveData[0] == 'I' && receiveData[1] == 'M')
    {
        motorA.i = data_Get;
        motorB.i = data_Get;
    }
    else if(receiveData[0] == 'D' && receiveData[1] == 'M')
    {
        motorA.d = data_Get;
        motorB.d = data_Get;
    }
    else if(receiveData[0] == 's' && receiveData[1] == 's')
    {
        /* 空指令，可用于调试 */
    }
    else if(receiveData[0] == 's' && receiveData[1] == 't')
    {
        /* 切换发送状态 */
        if(stopsend)
            stopsend = 0;
        else
            stopsend = 1;
    }
    else if(receiveData[0] == 'v' && receiveData[1] == 't')
    {
        vt = data_Get;
    }
    else if(receiveData[0] == 'a' && receiveData[1] == 't')
    {
        angle.target = data_Get;
    }

    /* 打印当前电机PID参数 */
    printf("%.2f,%.4f,%.2f\n", motorA.p, motorA.i, motorA.d);
}
