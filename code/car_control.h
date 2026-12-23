/*
 * car_control.h
 *
 *  Created on: 2026年12月18日
 *      Author: wu
 */

#ifndef CODE_CAR_CONTROL_H_
#define CODE_CAR_CONTROL_H_

#include "zf_common_typedef.h"
#include "servo_control.h"
#include "motor_control.h"
#include "zf_device_ips114.h"
#include "image_process.h"
#include "state_detect.h"
#include "zf_driver_pit.h"   // CCU60_CH0 / pit_ms_init：car_control.c 单独包含本头文件时也需要
#include "isr_config.h"
#include "buzzer.h"


typedef struct
{
        float kp;
        float ki;
        float kd;
        float imax;
}servo_pid_param;
// car_state 枚举已移到 state_detect.h（上面第 15 行包含），
// 两个头文件不再互相包含。

// 全局变量定义在 car_control.c 中，头文件里只做 extern 声明，
// 否则每个包含本头文件的 .c 都会定义一份，链接时报重复定义。
extern int         pit_cycle_ms;                       // pit中断周期，以毫秒计
extern volatile float target_center;                  // CPU1 计算、CPU0 的 PIT 中断读取
extern uint8       bin_image[MT9V03X_H][MT9V03X_W];
extern track_info  track;
extern volatile car_state car_state_now;

void car_init(servo_pid_param *servo_param);
float car_image_center_process(void);
void car_control(void);




#endif /* CODE_CAR_CONTROL_H_ */
