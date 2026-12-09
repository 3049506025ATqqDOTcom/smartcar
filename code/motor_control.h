/*
 * motor_control.h
 *
 *  Created on: 2026年12月8日
 *      Author: wu
 */

#ifndef CODE_MOTOR_CONTROL_H_
#define CODE_MOTOR_CONTROL_H_
#include "zf_common_typedef.h"
#include "zf_driver_pwm.h"  // defines pwm_channel_enum
#include "zf_driver_gpio.h" // defines gpio_pin_enum
#include "zf_driver_delay.h"
typedef struct //左右轮引脚存储结构
{
    pwm_channel_enum L_pwm;
    gpio_pin_enum L_dir;
    pwm_channel_enum R_pwm;
    gpio_pin_enum R_dir;
} LRmotors;

int motor_duty_limit(int *input);
void motor_init(pwm_channel_enum L_pwm, gpio_pin_enum L_dir, pwm_channel_enum R_pwm, gpio_pin_enum R_dir);
float duty_ratio_set(float dutyratio);
void motor_speed(int duty);
void direction_set(int dir);
void motor_break(int time_ms);

#endif /* CODE_MOTOR_CONTROL_H_ */
