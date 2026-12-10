/*
 * servo_control.c
 *
 *  Created on: 2026/12/9
 *      Author: wu
 */
#include "servo_control.h"


static pwm_channel_enum servo_channel = ATOM1_CH1_P33_9;
static PidStruct servo_pid;
static PidParam pid_param = {1.0f, 0.0f, 0.0f, 0.01f}; // kp, ki, kd, dt in seconds
static PidMax pid_limits = {20.0f, -86.0f, 82.0f};     // iMax, min, max correction
static PidValue pid_value = {0};
static PidImprove pid_improve;
static int middle_pwm = 780;  // 舵机中值pwm
static int max_pwm = 862;//最大值pwm
static int min_pwm = 694;//最小值pwm

/*
 * 舵机初始化
 * 内部调用
 * 参数：
 * channel:舵机pwm通道
 * 注意舵机pwm频率是50Hz，请不要把它放在电机的通道中
 */
pwm_channel_enum servo_init(pwm_channel_enum input_channel)
{
    servo_channel = input_channel;
    pwm_init(servo_channel, 50, middle_pwm);
    return servo_channel;
}
/*
 * pid舵机控制初始化
 * 参数：
 * kp,ki,kd:pid控制参数
 * interrupt_cycle:中断周期, 以毫秒计
 * imax:积分项限幅
 */
void servo_control_init(float kp, float ki, float kd, int interrupt_cycle, float imax)
{
    float dt = (float)interrupt_cycle / 1000.0f;
    pid_param.kp = kp;
    pid_param.ki = ki;
    pid_param.kd = kd;
    pid_param.dt = dt;
    pid_limits.iMax = imax;
    PidInit(&servo_pid, &pid_improve, &pid_param, &pid_limits, &pid_value);
    servo_init(ATOM1_CH1_P33_9);
}
/*
 * 舵机限幅
 * 内部调用
 * 参数：
 * input:输入的舵机pwm值
 */
int servo_pwm_limit(int *input)
{
    if (*input > max_pwm){
        *input = max_pwm;
    }else if(*input < min_pwm){
        *input = min_pwm;
    }
    return *input;
}

/*
 * 舵机输出
 * 参数：
 * servo_duty:输出给舵机的pwm占空比
 */
int servo_set(int servo_duty)
{
    pwm_set_duty(servo_channel, servo_pwm_limit(&servo_duty));
    return servo_duty;
}
/*
 * pid舵机控制
 * 参数：
 * target_middle:扫线得出的目标中线
 */
int servo_control(float target_middle)
{
    float correction = PidLocCtrl_Classic(&servo_pid, 93.5f, target_middle);
    int duty = 780 + (int)correction;
    servo_set((uint32) duty);
    return duty;
}
