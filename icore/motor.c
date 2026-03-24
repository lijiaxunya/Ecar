/**
  ******************************************************************************
  * @file    motor.c
  * @brief   电机驱动控制模块
  * @details 实现电机PWM控制、方向控制和目标速度设置
  ******************************************************************************
  */

#include "headfile.h"

/* 全局变量定义 */
uint8_t motor_stop_flag = 0;      /* 电机停止标志，1=立即停止，0=运行 */
uint8_t motor_smooth_stop = 0;    /* 平滑停止标志，1=平滑减速到0，0=正常运行 */

/**
  * @brief  设置电机A的PWM占空比和方向
  * @param  duty: PWM占空比，范围[-999, 999]
  *         正值：后退，负值：前进
  * @note   根据duty的正负自动设置电机转动方向
  * @retval 无
  */
void motorA_duty(int duty)
{
    int8_t flag = 1;

    /* 判断方向 */
    if(duty < 0)
    {
        flag = -1;
        duty = abs(duty);   /* abs函数取绝对值 */
    }

    /* 限幅保护 */
    if(duty > 999)
    {
        duty = 999;
    }

    /* 设置PWM占空比 */
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, duty);

    /* 设置电机方向 */
    if(flag > 0)
    {
        A_back();
    }
    if(flag < 0)
    {
        A_go();
    }
}

/**
  * @brief  设置电机B的PWM占空比和方向
  * @param  duty: PWM占空比，范围[-999, 999]
  *         正值：后退，负值：前进
  * @note   根据duty的正负自动设置电机转动方向
  * @retval 无
  */
void motorB_duty(int duty)
{
    int8_t flag = 1;

    /* 判断方向 */
    if(duty < 0)
    {
        duty = abs(duty);
        flag = -1;
    }

    /* 限幅保护 */
    if(duty > 999)
    {
        duty = 999;
    }

    /* 设置PWM占空比 */
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, duty);

    /* 设置电机方向 */
    if(flag > 0)
    {
        B_back();
    }
    if(flag < 0)
    {
        B_go();
    }
}

/**
  * @brief  设置电机目标速度（基础速度13）
  * @param  dutyA: 电机A的速度增量
  * @param  dutyB: 电机B的速度增量
  * @note   基础速度为13，用于速度环控制
  * @retval 无
  */
void motor_target_set(int dutyA, int dutyB)
{
    int basis = 13;     /* 基础电压（对应速度88） */
    motorA.target = basis + dutyA;
    motorB.target = basis + dutyB;
}

/**
  * @brief  设置电机目标速度（基础速度25）
  * @param  dutyA: 电机A的速度增量
  * @param  dutyB: 电机B的速度增量
  * @note   基础速度为25，用于较高速度场景
  * @retval 无
  */
void motor_target_set2(int dutyA, int dutyB)
{
    int basis = 25;     /* 基础电压 */
    motorA.target = basis + dutyA;
    motorB.target = basis + dutyB;
}

/**
  * @brief  设置电机目标速度（基础速度5）
  * @param  dutyA: 电机A的速度增量
  * @param  dutyB: 电机B的速度增量
  * @note   基础速度为5，用于低速场景
  * @retval 无
  */
void motor_target_set3(int dutyA, int dutyB)
{
    int basis = 5;      /* 基础电压 */
    motorA.target = basis + dutyA;
    motorB.target = basis + dutyB;
}

/**
  * @brief  设置电机目标速度（基础速度10）
  * @param  dutyA: 电机A的速度增量
  * @param  dutyB: 电机B的速度增量
  * @note   基础速度为10，用于中等速度场景
  * @retval 无
  */
void motor_target_set4(int dutyA, int dutyB)
{
    int basis = 10;     /* 基础电压 */
    motorA.target = basis + dutyA;
    motorB.target = basis + dutyB;
}

/**
  * @brief  电机PWM初始化
  * @note   启动TIM1的PWM通道1和通道4
  * @retval 无
  */
void Motor_init(void)
{
    /* 初始化PWM通道 */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
}

/* ========== 电机方向控制函数 ========== */

/**
  * @brief  电机A前进
  * @note   设置电机A的方向引脚，使其向前转动
  * @retval 无
  */
void A_go(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
}

/**
  * @brief  电机A后退
  * @note   设置电机A的方向引脚，使其向后转动
  * @retval 无
  */
void A_back(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
}

/**
  * @brief  电机B前进
  * @note   设置电机B的方向引脚，使其向前转动
  * @retval 无
  */
void B_go(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
}

/**
  * @brief  电机B后退
  * @note   设置电机B的方向引脚，使其向后转动
  * @retval 无
  */
void B_back(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
}

/**
  * @brief  电机停止（直接控制）
  * @note   直接将所有方向引脚置低，PWM清零，设置停止标志
  *         此函数会禁用PID输出，直到调用stop2()或重新设置目标速度
  * @retval 无
  */
void stop(void)
{
    /* 设置停止标志，禁用PID输出 */
    motor_stop_flag = 1;
    
    /* 方向引脚全部置低 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    
    /* PWM占空比清零 */
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, 0);
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, 0);
}
/**
  * @brief  电机平滑停止
  * @note   设置平滑停止标志，PID会将速度平滑减速到0
  *         当速度接近0时，自动清零PWM并设置motor_stop_flag
  * @retval 无
  */
void stop2(void)
{
    motor_smooth_stop = 1;  /* 设置平滑停止标志 */
}

/**
  * @brief  解除电机停止状态
  * @note   清除motor_stop_flag和motor_smooth_stop，恢复PID控制
  *         在启动小车前调用
  * @retval 无
  */
void motor_release(void)
{
    motor_stop_flag = 0;
    motor_smooth_stop = 0;
}
