/**
  ******************************************************************************
  * @file    mpu6050.c
  * @brief   MPU6050传感器驱动模块
  * @details 实现MPU6050六轴传感器的初始化和数据读取
  ******************************************************************************
  */

#include "MPU6050.h"
#include <math.h>

/* MPU6050寄存器地址定义 */
#define MPU6050_ADDRESS			0xD0
#define	MPU6050_SMPLRT_DIV		0x19
#define	MPU6050_CONFIG			0x1A
#define	MPU6050_GYRO_CONFIG		0x1B
#define	MPU6050_ACCEL_CONFIG	0x1C
#define	MPU6050_ACCEL_XOUT_H	0x3B
#define	MPU6050_ACCEL_XOUT_L	0x3C
#define	MPU6050_ACCEL_YOUT_H	0x3D
#define	MPU6050_ACCEL_YOUT_L	0x3E
#define	MPU6050_ACCEL_ZOUT_H	0x3F
#define	MPU6050_ACCEL_ZOUT_L	0x40
#define	MPU6050_TEMP_OUT_H		0x41
#define	MPU6050_TEMP_OUT_L		0x42
#define	MPU6050_GYRO_XOUT_H		0x43
#define	MPU6050_GYRO_XOUT_L		0x44
#define	MPU6050_GYRO_YOUT_H		0x45
#define	MPU6050_GYRO_YOUT_L		0x46
#define	MPU6050_GYRO_ZOUT_H		0x47
#define	MPU6050_GYRO_ZOUT_L		0x48
#define	MPU6050_PWR_MGMT_1		0x6B
#define	MPU6050_PWR_MGMT_2		0x6C
#define	MPU6050_WHO_AM_I		0x75

/* 全局变量定义 */
int16_t Ax, Gx, Ay, Gy, Az, Gz;
float roll_a, pitch_a, yaw_g, roll_g, pitch_g, yaw, roll, pitch;
uint16_t count, num;

/**
  * @brief  MPU6050初始化
  * @note   配置MPU6050的工作参数：
  *         1. 设备复位
  *         2. 唤醒设备
  *         3. 设置采样率
  *         4. 设置加速度计量程为2g
  *         5. 设置陀螺仪量程为2000°/s
  * @retval 无
  */
void MPU6050_Init(void)
{
    uint8_t i;
    uint8_t datawrite[] = {0x80, 0x00, 0x19, 0x00, 0x18};

    /* 设备复位 */
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDRESS, MPU6050_PWR_MGMT_1,
                      I2C_MEMADD_SIZE_8BIT, &datawrite[0], 8, 1000);
    HAL_Delay(100);

    /* 设备唤醒 */
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDRESS, MPU6050_PWR_MGMT_1,
                      I2C_MEMADD_SIZE_8BIT, &datawrite[1], 8, 1000);
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDRESS, MPU6050_PWR_MGMT_2,
                      I2C_MEMADD_SIZE_8BIT, &datawrite[1], 8, 1000);  /* 开启所有轴 */

    /* 设置采样率 */
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDRESS, MPU6050_SMPLRT_DIV,
                      I2C_MEMADD_SIZE_8BIT, &datawrite[2], 8, 1000);

    /* 设置加速度计量程为2g */
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDRESS, MPU6050_ACCEL_CONFIG,
                      I2C_MEMADD_SIZE_8BIT, &datawrite[3], 8, 1000);

    /* 设置陀螺仪量程为2000°/s */
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDRESS, MPU6050_GYRO_CONFIG,
                      I2C_MEMADD_SIZE_8BIT, &datawrite[4], 8, 1000);
}

/**
  * @brief  读取MPU6050数据
  * @note   读取Z轴加速度和陀螺仪数据
  *         对陀螺仪零飘进行补偿（-15 < Gz < -5时设为0）
  * @retval 无
  */
void MPU6050_getdate(void)
{
    uint8_t DataHx, DataLx, DataHy, DataLy, DataHz, DataLz, DataH, DataL;

    /* 读取Z轴加速度数据 */
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, MPU6050_ACCEL_ZOUT_H,
                     I2C_MEMADD_SIZE_8BIT, &DataHz, 8, HAL_MAX_DELAY);
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, MPU6050_ACCEL_ZOUT_L,
                     I2C_MEMADD_SIZE_8BIT, &DataLz, 8, HAL_MAX_DELAY);
    Az = DataLz | (DataHz << 8);

    /* 读取Z轴陀螺仪数据 */
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, MPU6050_GYRO_ZOUT_H,
                     I2C_MEMADD_SIZE_8BIT, &DataH, 8, HAL_MAX_DELAY);
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, MPU6050_GYRO_ZOUT_L,
                     I2C_MEMADD_SIZE_8BIT, &DataL, 8, HAL_MAX_DELAY);
    Gz = DataL | (DataH << 8);

    /* 缓解零飘问题：当数值在-15到-5之间时，认为是零飘 */
    if(-15 < Gz && Gz < -5)
    {
        Gz = 0;
    }
}
