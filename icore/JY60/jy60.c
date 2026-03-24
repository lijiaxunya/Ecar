/**
  ******************************************************************************
  * @file    jy60.c
  * @brief   JY60姿态传感器驱动模块
  * @details 实现JY60六轴姿态传感器的初始化和数据读取
  ******************************************************************************
  */

#include "headfile.h"

/* 数据更新标志位定义 */
#define ACC_UPDATE		0x01
#define GYRO_UPDATE		0x02
#define ANGLE_UPDATE	0x04
#define MAG_UPDATE		0x08
#define READ_UPDATE		0x80

static volatile char s_cDataUpdate = 0, s_cCmd = 0xff;
const uint32_t c_uiBaud[10] = {0, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};
float fAcc[3], fGyro[3], fAngle[3];
float jy60_Yaw;

static void CmdProcess(void);
static void AutoScanSensor(void);
static void SensorUartSend(uint8_t *p_data, uint32_t uiSize);
static void SensorDataUpdata(uint32_t uiReg, uint32_t uiRegNum);
static void Delayms(uint16_t ucMs);

uint8_t RxBuffer;

/**
  * @brief  传感器串口发送函数
  * @param  p_data: 数据指针
  * @param  uiSize: 数据大小
  * @note   通过USART2发送数据到JY60传感器
  * @retval 无
  */
static void SensorUartSend(uint8_t *p_data, uint32_t uiSize)
{
    HAL_UART_Transmit(&huart2, p_data, uiSize, 999);
}

/**
  * @brief  延时函数
  * @param  ucMs: 延时毫秒数
  * @retval 无
  */
static void Delayms(uint16_t ucMs)
{
    HAL_Delay(ucMs);
}

/**
  * @brief  传感器数据更新回调函数
  * @param  uiReg: 寄存器地址
  * @param  uiRegNum: 寄存器数量
  * @note   当传感器数据更新时调用，设置相应的更新标志位
  * @retval 无
  */
static void SensorDataUpdata(uint32_t uiReg, uint32_t uiRegNum)
{
    int i;
    for(i = 0; i < uiRegNum; i++)
    {
        switch(uiReg)
        {
            case AZ:    /* 加速度Z轴 */
                s_cDataUpdate |= ACC_UPDATE;
                break;
            case GZ:    /* 陀螺仪Z轴 */
                s_cDataUpdate |= GYRO_UPDATE;
                break;
            case HZ:    /* 磁场Z轴 */
                s_cDataUpdate |= MAG_UPDATE;
                break;
            case Yaw:   /* 偏航角 */
                s_cDataUpdate |= ANGLE_UPDATE;
                break;
            default:
                s_cDataUpdate |= READ_UPDATE;
                break;
        }
        uiReg++;
    }
}

/**
  * @brief  JY60初始化
  * @note   初始化JY60传感器，配置通信协议和回调函数
  * @retval 无
  */
void jy60_init(void)
{
    WitInit(WIT_PROTOCOL_NORMAL, 0x50);
    WitSerialWriteRegister(SensorUartSend);
    WitRegisterCallBack(SensorDataUpdata);
    WitDelayMsRegister(Delayms);
    HAL_UART_Receive_IT(&huart2, &RxBuffer, 1);     /* 开启串口接收中断 */
    HAL_Delay(100);
}

/**
  * @brief  串口接收完成中断回调函数
  * @param  huart: 串口句柄指针
  * @note   处理JY60传感器通过USART2发送的数据
  * @retval 无
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART2)
    {
        WitSerialDataIn(RxBuffer);
        HAL_UART_Receive_IT(&huart2, &RxBuffer, 1); /* 重新开启接收中断 */
    }
}

/**
  * @brief  读取JY60数据
  * @note   读取并打印角度数据
  * @retval 无
  */
void jy60_read(void)
{
    if(s_cDataUpdate)
    {
        fAngle[2] = sReg[Yaw] / 32768.0f * 180.0f;

        if(s_cDataUpdate & ANGLE_UPDATE)
        {
            printf("%.3f\n", fAngle[2]);
            s_cDataUpdate &= ~ANGLE_UPDATE;
        }
    }
}

/**
  * @brief  读取JY60的Yaw角度
  * @note   获取当前偏航角并更新到jy60_Yaw变量
  * @retval 无
  */
void jy60_read_Yaw(void)
{
    if(s_cDataUpdate & ANGLE_UPDATE)
    {
        jy60_Yaw = sReg[Yaw] / 32768.0f * 180.0f;
        s_cDataUpdate &= ~ANGLE_UPDATE;
    }
}
