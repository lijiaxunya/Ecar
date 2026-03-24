/**
  ******************************************************************************
  * @file    pid.c
  * @brief   PID控制算法实现及小车运动控制状态机
  * @details 包含位置式和增量式PID算法、速度环控制、多种运动模式状态机
  ******************************************************************************
  */

#include "pid.h"

/* 全局变量定义 */
uint16_t PWM;
pid_t motorA;           /* 电机A PID结构体 */
pid_t motorB;           /* 电机B PID结构体 */
pid_t angle;            /* 角度环 PID结构体 */
int tarr;
int cycle = 0;          /* 循环计数 */
int turn_OK = 1;        /* 转弯完成标志 */
uint8_t stop_flag = 1;  /* 停止标志 */

/* 状态标志位 */
int OK_flag1 = 1, OK_flag2 = 1, OK_flag3 = 1, OK_flag4 = 1, OK_flag5 = 1, OK_flag6 = 1;
uint8_t state_flag = 0; /* 当前状态 */
uint8_t lastflag = 0;   /* 上一次状态 */
uint8_t flash = 0;      /* 闪烁标志 */
int16_t count_300;

/* 首次进入标志 */
uint8_t frist_in1 = 1, frist_in2 = 1, frist_in3 = 1, frist_in4 = 1, frist_in5 = 1, frist_in6 = 1;

/**
  * @brief  PID初始化函数
  * @param  pid: PID结构体指针
  * @param  mode: PID模式 (DELTA_PID/POSITION_PID)
  * @param  p: 比例系数
  * @param  i: 积分系数
  * @param  d: 微分系数
  * @retval 无
  */
void pid_init(pid_t *pid, uint32_t mode, float p, float i, float d)
{
    uint8_t j;

    pid->pid_mode = mode;
    pid->p = p;
    pid->i = i;
    pid->d = d;

    /* 初始化目标值和当前值 */
    pid->target = 0;
    pid->now = 0;
    /* 清零误差数组 */
    for(j = 0; j < 3; j++)
    {pid->error[j] = 0;}	
    /* 清零输出值 */
    pid->pout = 0;
    pid->iout = 0;
    pid->dout = 0;
    pid->out = 0;
    
    /* 初始化积分限幅和分离阈值（默认值） */
    pid->iout_max = 300;        /* 积分输出限幅默认值 */
    pid->error_threshold = 50;  /* 积分分离阈值默认值 */
}

/**
  * @brief  PID高级初始化函数（带积分限幅和分离）
  * @param  pid: PID结构体指针
  * @param  mode: PID模式 (DELTA_PID/POSITION_PID)
  * @param  p: 比例系数
  * @param  i: 积分系数
  * @param  d: 微分系数
  * @param  i_max: 积分输出限幅值
  * @param  err_thr: 积分分离误差阈值
  * @retval 无
  */
void pid_init_advanced(pid_t *pid, uint32_t mode, float p, float i, float d, float i_max, float err_thr)
{
    pid_init(pid, mode, p, i, d);
    pid->iout_max = i_max;
    pid->error_threshold = err_thr;
}

/**
  * @brief  PID计算函数
  * @param  pid: PID结构体指针
  * @note   根据pid->target和pid->now计算PID输出值
  *         支持位置式和增量式两种模式
  *         新增：积分限幅和积分分离功能
  * @retval 无
  */
void pid_cal(pid_t *pid)
{
    float error_abs;
    
    /* 计算当前偏差 */
    pid->error[0] = pid->target - pid->now;
    error_abs = (pid->error[0] > 0) ? pid->error[0] : -pid->error[0];

    /* 根据模式选择算法 */
    if(pid->pid_mode == DELTA_PID)  /* 增量式PID */
    {
        pid->pout = pid->p * (pid->error[0] - pid->error[1]);
        
        /* 积分分离：误差较大时不进行积分 */
        if(error_abs < pid->error_threshold)
        {
            pid->iout = pid->i * pid->error[0];
        }
        else
        {
            pid->iout = 0;  /* 大误差时取消积分作用 */
        }
        
        /* 积分限幅 */
        if(pid->iout > pid->iout_max)
            pid->iout = pid->iout_max;
        if(pid->iout < -pid->iout_max)
            pid->iout = -pid->iout_max;
            
        pid->dout = pid->d * (pid->error[0] - 2 * pid->error[1] + pid->error[2]);
        pid->out += pid->pout + pid->iout + pid->dout;
    }
    else if(pid->pid_mode == POSITION_PID)  /* 位置式PID */
    {
        pid->pout = pid->p * pid->error[0];     /* 比例项 */
        
        /* 积分分离：误差较大时不进行积分 */
        if(error_abs < pid->error_threshold)
        {
            pid->iout += pid->i * pid->error[0];    /* 积分项累加 */
        }
        /* 大误差时不累加积分，保持当前值 */
        
        /* 积分限幅 */
        if(pid->iout > pid->iout_max)
            pid->iout = pid->iout_max;
        if(pid->iout < -pid->iout_max)
            pid->iout = -pid->iout_max;
            
        pid->dout = pid->d * (pid->error[0] - pid->error[1]); /* 微分项 */
        pid->out = pid->pout + pid->iout + pid->dout;
    }

    /* 记录历史偏差 */
    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
}

/**
  * @brief  PID输出限幅函数
  * @param  pid: PID结构体指针
  * @note   将PID输出限制在[-999, 999]范围内
  * @retval 无
  */
void pidout_limit(pid_t *pid)
{
    if(pid->out >= 999)	
        pid->out = 999;
    if(pid->out <= -999)
        pid->out = -999;
}

/**
  * @brief  速度环控制函数
  * @note   读取编码器值，计算PID，输出到电机
  *         如果设置了motor_stop_flag，则清零PWM输出
  *         如果设置了motor_smooth_stop，则平滑减速到0
  * @retval 无
  */
void V_huan(void)
{
    /* 如果设置了立即停止标志，清零PWM并返回 */
    if(motor_stop_flag)
    {
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, 0);
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, 0);
        return;
    }
    
    /* 如果设置了平滑停止标志，目标速度设为0，由PID控制减速 */
    if(motor_smooth_stop)
    {
        motorA.target = 0;
        motorB.target = 0;
        
        /* 读取当前速度 */
        motorA.now = Encoder_cntA;
        motorB.now = Encoder_cntB;

        /* PID计算 */
        pid_cal(&motorA);
        pid_cal(&motorB);

        /* 输出限幅 */
        pidout_limit(&motorA);
        pidout_limit(&motorB);

        /* PID输出值控制电机 */
        motorB_duty(motorB.out);
        motorA_duty(motorA.out);
        
        /* 当PID输出接近0时，说明速度已降到很低，清零PWM并设置停止标志 */
        if((abs(motorA.out) < 50) && (abs(motorB.out) < 50))
        {
            __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, 0);
            __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, 0);
            motor_stop_flag = 1;  /* 设置停止标志，防止继续运行 */
            motor_smooth_stop = 0; /* 清除平滑停止标志 */
        }
        return;
    }
    
    /* 正常运行模式 */
    /* 读取当前速度 */
    motorA.now = Encoder_cntA;
    motorB.now = Encoder_cntB;

    /* PID计算 */
    pid_cal(&motorA);
    pid_cal(&motorB);

    /* 输出限幅 */
    pidout_limit(&motorA);
    pidout_limit(&motorB);

    /* PID输出值控制电机 */
    motorB_duty(motorB.out);
    motorA_duty(motorA.out);
}

/* ==================== 模式3和模式4的状态标志函数 ==================== */

/**
  * @brief  状态1：第一段直线行驶
  * @note   使用角度环保持直线，根据距离判断状态结束
  * @retval 无
  */
void flag1(void)
{
    if(turn_OK)
    {
        angle.target = 33;
        angle.now = jy60_Yaw;
        pid_cal(&angle);
        motor_target_set4(-angle.out, angle.out);
        if(angle.now >= 32)
        {
            turn_OK = 0;
        }
    }
    else
    {
        angle.target = 34;
        angle.now = jy60_Yaw;
        pid_cal(&angle);
        motor_target_set2(-angle.out, angle.out);
    }
    if((distanceB >= 8700))
    {
        OK_flag1 = 0;
    }
}

/**
  * @brief  状态2：第二段直线行驶
  * @note   角度目标值为3度，根据角度范围判断状态结束
  * @retval 无
  */
void flag2(void)
{
    angle.now = jy60_Yaw;
    angle.target = 3;
    pid_cal(&angle);
    motor_target_set4(-angle.out, angle.out);
    if((angle.now <= 8) && (angle.now >= -5))
    {
        OK_flag2 = 0;
    }
}

/**
  * @brief  状态3：第三段循迹
  * @note   使用左侧循迹，根据距离判断状态结束
  * @retval 无
  */
void flag3(void)
{
    if(jy60_Yaw < 0)
    {
        jy60_Yaw += 360;
    }
    angle.now = jy60_Yaw;
    track_L();
    if(distanceA >= 9000)
    {
        OK_flag3 = 0;
    }
}

/**
  * @brief  状态4：第四段直线行驶
  * @note   角度目标值为155度，根据距离判断状态结束
  * @retval 无
  */
void flag4(void)
{
    if(jy60_Yaw < 0)
    {
        jy60_Yaw += 360;
    }
    angle.now = jy60_Yaw;

    if(turn_OK)
    {
        angle.target = 155;
        pid_cal(&angle);
        motor_target_set4(-angle.out, angle.out);
        if(angle.now <= 160)
        {
            turn_OK = 0;
        }
    }
    else
    {
        angle.now = jy60_Yaw;
        angle.target = 155;
        pid_cal(&angle);
        motor_target_set2(-angle.out, angle.out);
    }
    if((distanceB >= 8700))
    {
        OK_flag4 = 0;
    }
}

/**
  * @brief  状态5：第五段直线行驶
  * @note   角度目标值为188度，根据角度范围判断状态结束
  * @retval 无
  */
void flag5(void)
{
    if(jy60_Yaw < 0)
    {
        jy60_Yaw += 360;
    }
    angle.now = jy60_Yaw;
    angle.target = 188;
    pid_cal(&angle);
    motor_target_set4(-angle.out, angle.out);
    if((angle.now >= 185) && (angle.now <= 195))
    {
        OK_flag5 = 0;
    }
}

/**
  * @brief  状态6：第六段循迹
  * @note   使用右侧循迹，根据距离判断状态结束
  * @retval 无
  */
void flag6(void)
{
    track_R();
    if(distanceA >= 5000)
    {
        OK_flag6 = 0;
    }
}

/* ==================== 运动模式控制函数 ==================== */

/**
  * @brief  模式4：完整赛道运行
  * @note   6段式状态机，包含循迹和角度控制
  * @retval 无
  */
void Carstart_M4(void)
{
    if(stop_flag)
    {
        /* 状态转移判断 */
        if(((Black() == 1) && lastflag == 0) || 
           ((Black() == 1) && (frist_in1 == 1) && (lastflag == 6) && (OK_flag6 == 0)))
        {
            state_flag = 1; frist_in1 = 0; frist_in2 = 1; frist_in6 = 1;
            cycle += 1; OK_flag6 = 1; flash = 1; distanceB = 0; distanceA = 0;
        }
        else if((((R1_state & R2_state & R3_state & M_state & L1_state & L2_state) == 0) || 
                 (distanceA >= 9000)) && (frist_in2 == 1) && (lastflag == 1) && (OK_flag1 == 0))
        {
            state_flag = 2; frist_in1 = 1; frist_in2 = 0; frist_in3 = 1;
            turn_OK = 1; OK_flag1 = 1; flash = 1; distanceA = 0;
        }
        else if((((R1_state & R2_state & R3_state & M_state & L1_state & L2_state) == 0) || 
                 (distanceA >= 9000)) && (frist_in5 == 1) && (lastflag == 4) && (OK_flag4 == 0))
        {
            state_flag = 5; frist_in4 = 1; frist_in5 = 0; frist_in6 = 1;
            turn_OK = 1; OK_flag4 = 1;
        }
        else if((Black() == 0) && (frist_in3 == 1) && (lastflag == 2) && (OK_flag2 == 0))
        {
            state_flag = 3; frist_in2 = 1; frist_in3 = 0; frist_in4 = 1;
            distanceA = 0; OK_flag2 = 1;
        }
        else if((Black() == 1) && (frist_in4 == 1) && (lastflag == 3) && (OK_flag3 == 0))
        {
            state_flag = 4; frist_in3 = 1; frist_in4 = 0; frist_in5 = 1;
            distanceA = 0; OK_flag3 = 1; flash = 1; distanceB = 0; distanceA = 0;
        }
        else if((Black() == 0) && (frist_in6 == 1) && (lastflag == 5) && (OK_flag5 == 0))
        {
            state_flag = 6; frist_in5 = 1; frist_in6 = 0; frist_in1 = 1;
            distanceA = 0; OK_flag5 = 1; flash = 1;
        }

        /* 状态执行 */
        switch(state_flag)
        {
            case 1: flag1(); break;
            case 2: flag2(); break;
            case 3: flag3(); break;
            case 4: flag4(); break;
            case 5: flag5(); break;
            case 6: flag6(); break;
        }
        V_huan();
        lastflag = state_flag;
        if(cycle >= 5)
        {
            stop_flag = 0;
        }
    }
    else
    {
        stop2();
    }
}

/**
  * @brief  模式1：简单循迹模式
  * @note   使用角度环保持直线，检测到黑线停止
  * @retval 无
  */
void Carstart_M1(void)
{
    if(stop_flag)
    {
        angle.target = 0;
        pid_cal(&angle);
        motor_target_set2(-angle.out, angle.out);
        V_huan();

        /* 检测到黑线停止：只要任意一个传感器返回0（黑线）就停止
         * R2_state~L3_state: 0=黑线, 1=白底
         * 使用==0判断是否有传感器检测到黑线 */
        if(((R1_state & R2_state & R3_state & M_state & L1_state & L2_state & L3_state) == 0))
        {
            state=0; stop_flag = 0; flash = 1;  /* 设置停止标志，触发停止 */
        }
    }
    else
    {
        stop2();
    }
}

/**
  * @brief  判断灰度传感器是否全部检测到黑线
  * @retval 1: 全部检测到黑线, 0: 未全部检测到
  */
int Black(void)
{
    if(((R1_state & R2_state & R3_state & M_state & L1_state & L2_state & L3_state) == 1))
    {
        return 1;
    }
    else
    {
        return 0;
    }
}

/**
  * @brief  LED闪烁控制
  * @note   控制板载LED闪烁300ms
  * @retval 无
  */
void BeeL(void)
{
    if(flash)
    {
        count_300 = 300;
        flash = 0;
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    }
}

/* ==================== 模式2状态函数 ==================== */

void flag1_M2(void)
{
    angle.target = 0;
    pid_cal(&angle);
    motor_target_set2(-angle.out, angle.out);
    if(distanceA >= 5300)
    {
        OK_flag1 = 0;
    }
}

void flag2_M2(void)
{
    track_L();

    if(jy60_Yaw < 0)
    {
        jy60_Yaw += 360;
    }
    angle.now = jy60_Yaw;
    if(distanceA >= 9900)
    {
        OK_flag2 = 0;
    }
}

void flag3_M2(void)
{
    if(jy60_Yaw < 0)
    {
        jy60_Yaw += 360;
    }
    angle.now = jy60_Yaw;
    angle.target = 185;
    pid_cal(&angle);
    motor_target_set2(-angle.out, angle.out);
    if(distanceA >= 5300)
    {
        OK_flag3 = 0;
    }
}

void flag4_M2(void)
{
    angle.now = jy60_Yaw;
    track_L();
    if((angle.now <= 5) && (angle.now >= -5))
    {
        OK_flag4 = 0;
    }
}

/**
  * @brief  模式2：4段式运行
  * @note   包含循迹和角度控制
  * @retval 无
  */
void Carstart_M2(void)
{
    if(stop_flag)
    {
        if((Black() == 1) && (frist_in1 == 1) && (lastflag == 0))
        {
            state_flag = 1; frist_in1 = 0; frist_in2 = 1; distanceA = 0;
        }
        else if((Black() == 0) && (frist_in2 == 1) && (OK_flag1 == 0) && (lastflag == 1))
        {
            state_flag = 2; frist_in1 = 1; frist_in2 = 0; frist_in3 = 1;
            flash = 1; distanceA = 0; OK_flag1 = 1;
        }
        else if((Black() == 1) && (frist_in3 == 1) && (OK_flag2 == 0) && (lastflag == 2))
        {
            state_flag = 3; frist_in2 = 1; frist_in3 = 0; frist_in4 = 1;
            flash = 1; distanceA = 0; OK_flag2 = 1;
        }
        else if((Black() == 0) && (frist_in4 == 1) && (OK_flag3 == 0) && (lastflag == 3))
        {
            state_flag = 4; frist_in3 = 1; frist_in4 = 0; frist_in5 = 1;
            flash = 1; distanceA = 0; OK_flag3 = 1;
        }
        else if((Black() == 1) && (frist_in5 == 1) && (OK_flag4 == 0) && (lastflag == 4))
        {
            stop_flag = 0; frist_in3 = 1; frist_in5 = 0;
            flash = 1; OK_flag4 = 1;
        }

        switch(state_flag)
        {
            case 1: flag1_M2(); break;
            case 2: flag2_M2(); break;
            case 3: flag3_M2(); break;
            case 4: flag4_M2(); break;
        }
        V_huan();
        lastflag = state_flag;
    }
    else
    {
        stop2();
    }
}

/**
  * @brief  模式3：6段式运行
  * @note   简化版6段状态机
  * @retval 无
  */
void Carstart_M3(void)
{
    if(stop_flag)
    {
        if((Black() == 1) && (lastflag == 0) && (frist_in1 == 1))
        {
            state_flag = 1; frist_in1 = 0; frist_in2 = 1; frist_in6 = 1;
            cycle += 1; OK_flag6 = 1; distanceB = 0; distanceA = 0;
        }
        else if((Black() == 0) && (frist_in2 == 1) && (lastflag == 1) && (OK_flag1 == 0))
        {
            state_flag = 2; frist_in1 = 1; frist_in2 = 0; frist_in3 = 1;
            turn_OK = 1; OK_flag1 = 1; flash = 1; distanceA = 0;
        }
        else if((Black() == 0) && (frist_in5 == 1) && (lastflag == 4) && (OK_flag4 == 0))
        {
            state_flag = 5; frist_in4 = 1; frist_in5 = 0; frist_in6 = 1;
            turn_OK = 1; OK_flag4 = 1; flash = 1; distanceA = 0;
        }
        else if((Black() == 0) && (frist_in3 == 1) && (lastflag == 2) && (OK_flag2 == 0))
        {
            state_flag = 3; frist_in2 = 1; frist_in3 = 0; frist_in4 = 1;
            distanceA = 0; OK_flag2 = 1;
        }
        else if((Black() == 1) && (frist_in4 == 1) && (lastflag == 3) && (OK_flag3 == 0))
        {
            state_flag = 4; frist_in3 = 1; frist_in4 = 0; frist_in5 = 1;
            OK_flag3 = 1; flash = 1; distanceB = 0; distanceA = 0;
        }
        else if((Black() == 0) && (frist_in6 == 1) && (lastflag == 5) && (OK_flag5 == 0))
        {
            state_flag = 6; frist_in5 = 1; frist_in6 = 0; frist_in1 = 1;
            distanceA = 0; OK_flag5 = 1;
        }
        else if((Black() == 1) && (lastflag == 6) && (OK_flag6 == 0))
        {
            stop_flag = 0; flash = 1;
        }

        switch(state_flag)
        {
            case 1: flag1(); break;
            case 2: flag2(); break;
            case 3: flag3(); break;
            case 4: flag4(); break;
            case 5: flag5(); break;
            case 6: flag6(); break;
        }
        V_huan();
        lastflag = state_flag;
    }
    else
    {
        stop2();
    }
}

/**
  * @brief  参数初始化函数
  * @note   每次按键后重新初始化所有标志位和变量
  * @retval 无
  */
void can_init(void)
{
    OK_flag1 = 1; OK_flag2 = 1; OK_flag3 = 1; OK_flag4 = 1; OK_flag5 = 1; OK_flag6 = 1;
    state_flag = 0; lastflag = 0; flash = 0;
    cycle = 0;
    frist_in1 = 1; frist_in2 = 1; frist_in3 = 1; frist_in4 = 1; frist_in5 = 1; frist_in6 = 1;
    turn_OK = 1; stop_flag = 1;
    distanceA = 0;
}
