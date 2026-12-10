/*
 * servo_control.h
 *
 *  Created on: 2026��12��9��
 *      Author: wu
 */

#ifndef USER_SERVO_CONTROL_H_
#define USER_SERVO_CONTROL_H_

#include "zf_driver_pwm.h"  // defines pwm_channel_enum

pwm_channel_enum servo_init(pwm_channel_enum input_channel);
int servo_pwm_limit(int *input);


#endif /* USER_SERVO_CONTROL_H_ */
