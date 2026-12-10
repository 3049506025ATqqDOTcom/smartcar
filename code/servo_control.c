/*
 * servo_control.c
 *
 *  Created on: 2026/12/9
 *      Author: wu
 */
#include "servo_control.h"

static pwm_channel_enum servo_channel = ATOM1_CH1_P33_9;

static int middle_pwm = 780;  // 舵机中值pwm
static int max_pwm = 862;//最大值pwm
static int min_pwm = 694;//最小值pwm

/*
 * 舵机初始化
 * 参数：
 * channel:舵机pwm通道
 * 中值pwm请在servo_control.h中修改
 * 注意舵机pwm频率是50Hz，请不要把它放在电机的通道中
 */
pwm_channel_enum servo_init(pwm_channel_enum input_channel)
{
    servo_channel = input_channel;
    pwm_init(servo_channel, 50, middle_pwm);
    return servo_channel;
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
