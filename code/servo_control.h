/*
 * servo_control.h
 *
 *  Created on: 2026��12��9��
 *      Author: wu
 */

#ifndef USER_SERVO_CONTROL_H_
#define USER_SERVO_CONTROL_H_

#include "zf_common_typedef.h"
#include "zf_driver_pwm.h"  // defines pwm_channel_enum
#include "PIDLib.h"

pwm_channel_enum servo_init(pwm_channel_enum input_channel);
void servo_control_init(float kp, float ki, float kd, int interrupt_cycle, float imax);
int servo_pwm_limit(int *input);
int servo_set(int servo_duty);
int servo_control(float target_middle);


#endif /* USER_SERVO_CONTROL_H_ */
