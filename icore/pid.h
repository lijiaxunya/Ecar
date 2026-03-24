/**
  ******************************************************************************
  * @file    pid.h
  * @brief   PID控制头文件
  * @details 定义PID结构体、枚举类型和函数声明
  ******************************************************************************
  */

#ifndef __PID_h_
#define __PID_h_

#include "headfile.h"

/**
  * @brief  PID模式枚举
  */
enum
{
    POSITION_PID,   /* 位置式PID */
    DELTA_PID,      /* 增量式PID */
};

/**
  * @brief  PID结构体定义
  */
typedef struct
{
    float target;       /* 目标值 */
    float now;          /* 当前值 */
    float error[3];     /* 误差数组，用于存储历史误差 */
    float p, i, d;      /* PID系数 */
    float pout, dout, iout; /* PID各项输出 */
    float out;          /* 总输出 */
    uint32_t pid_mode;  /* PID模式 */
    float iout_max;     /* 积分输出限幅值 */
    float error_threshold;  /* 积分分离误差阈值 */
} pid_t;

/* 外部变量声明 */
extern uint8_t flash;
extern int16_t count_300;
extern uint8_t ms_10000;

/* 函数声明 */
int findX(void);
void pid_cal(pid_t *pid);
void pid_control(void);
void pid_init(pid_t *pid, uint32_t mode, float p, float i, float d);
void pid_init_advanced(pid_t *pid, uint32_t mode, float p, float i, float d, float i_max, float err_thr);
void motor_target_set(int spe1, int spe2);
void pidout_limit(pid_t *pid);
void Angle_limit(pid_t *pid);
void start_track(uint8_t stateA);
void start_turn(uint8_t stateA);
void Carstart_M4(void);
void Carstart_M2(void);
void Carstart_M3(void);
void Carstart_M1(void);
void can_init(void);
void car_stop(void);
int Black(void);
void judement_state(void);
void V_huan(void);
void BeeL(void);

/* 外部标志位变量 */
extern int OK_flag1, OK_flag2, OK_flag3;
extern uint8_t state_flag;
extern uint8_t lastflag;
extern pid_t motorA;
extern pid_t motorB;
extern pid_t angle;
extern int cycle;
extern uint8_t frist_in1, frist_in2, frist_in3, frist_in4, frist_in5, frist_in6;

#endif
