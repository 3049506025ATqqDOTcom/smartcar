/*
 * motor_control.c
 *
 *  Created on: 2026年12月8日
 *      Author: wu
 */
#include "motor_control.h"
#include <math.h>

typedef struct //左右轮引脚存储结构
{
    pwm_channel_enum L_pwm;
    gpio_pin_enum L_dir;
    pwm_channel_enum R_pwm;
    gpio_pin_enum R_dir;
} LRmotors;

static float LRspeedratio = 1.0f;

static LRmotors motors;

/*
 * 电机初始化函数
 * 参数：
 * L_pwm:左电机pwm通道
 * L_dir:左电机方向引脚
 * R_pwm:右电机pwm通道
 * R_dir:右电机方向引脚
 */
void motor_init(pwm_channel_enum L_pwm, gpio_pin_enum L_dir, pwm_channel_enum R_pwm, gpio_pin_enum R_dir)
{
    motors.L_pwm = L_pwm;
    motors.R_pwm = R_pwm;
    motors.L_dir = L_dir;
    motors.R_dir = R_dir;
    pwm_init(motors.L_pwm, 10000, 0);
    pwm_init(motors.R_pwm, 10000, 0);
    gpio_init(motors.L_dir, GPO, 1, GPO_PUSH_PULL);
    gpio_init(motors.R_dir, GPO, 1, GPO_PUSH_PULL);
}
/*
 * 电机占空比限幅
 * 内部调用
 */
int motor_duty_limit(int *input)
{
    int output;
    if (*input < 0){
        output = 0;
    }else if (*input > 10000){
        output = 10000;
    }else{
        output = *input;
    }
    *input = output;
    return output;
}
/*
 * 占空比之比设置
 * 没有左右轮pid时手动调占空比差，等于1时duty相等(轮速不一定相等)
 * 参数：
 * dutyratio:左比右duty之比
 */
float duty_ratio_set(float dutyratio)
{
    if (dutyratio <= 0){
        dutyratio = 1;
    }
    LRspeedratio = sqrt(dutyratio);
    return LRspeedratio;
}
/*
 * 轮速调节
 * 自动设置轮速差
 * 参数：
 * duty:电机pwm占空比，范围0~10000
 */
void motor_speed(int duty)
{

    int Lduty = duty * LRspeedratio;
    int Rduty = duty / LRspeedratio;
    pwm_set_duty(motors.L_pwm, motor_duty_limit(&Lduty));
    pwm_set_duty(motors.R_pwm, motor_duty_limit(&Rduty));
}
/*
 * 前进/倒车设置
 * 参数：
 * dir:方向，非0为前进，0为后退
 */
void direction_set(int dir)
{
    // gpio_set_level 的电平参数是 uint8(unsigned char)，
    // 直接传入 int 会隐式截断（ctc W560）；先归一化成 0/1 再显式转换，
    // 也避免 dir 为 256 等值时被截断成 0 而导致方向反转。
    uint8 level = (uint8)(dir ? 1 : 0);
    gpio_set_level(motors.L_dir, level);
    gpio_set_level(motors.R_dir, level);
}
/*
 * 急刹车
 * 参数：
 * time_ms:刹车时间，以毫秒计，调成0自然停下
 */
void motor_break(int time_ms)
{
    if (time_ms > 0){
        gpio_toggle_level(motors.L_dir);
        gpio_toggle_level(motors.R_dir);
        system_delay_ms(time_ms);
        gpio_toggle_level(motors.L_dir);
        gpio_toggle_level(motors.R_dir);
    }
        pwm_set_duty(motors.L_pwm, 0);
        pwm_set_duty(motors.R_pwm, 0);
}
