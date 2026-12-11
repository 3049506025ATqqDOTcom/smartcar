/*
 * car_control.h
 *
 * 整车控制层：把 code 里的图像、舵机、电机三个库串起来
 *   car_init()          上电初始化（在 core0_main 里调用一次）
 *   car_image_process() 每帧图像调用一次，输出 servo_control() 需要的 target_middle
 *   car_control_isr()   放进 isr.c 的 PIT 中断，周期执行电机 + 舵机控制
 *
 *  Created on: 2026年12月11日
 *      Author: wu
 */

#ifndef CODE_CAR_CONTROL_H_
#define CODE_CAR_CONTROL_H_

#include "zf_common_headfile.h"   // 库公共头，内含 motor_control.h / servo_control.h / PIDLib.h
#include "image_process.h"        // 摄像头、二值化、扫线、track_info

//====================================================可调参数====================================================
#define CAR_IMAGE_CENTER        ((float)(MT9V03X_W - 1) / 2.0f)  // 图像中心 = 93.5f，与 servo_control() 里的 93.5f 一致
#define CAR_CONTROL_PERIOD_MS   (10)        // PIT 控制中断周期(ms)，必须与 pit_ms_init / servo_control_init 一致
#define CAR_CAMERA_EXPOSURE     (100)       // 摄像头曝光时间

#define CAR_SERVO_KP            (1.0f)      // 舵机位置式 PID 参数
#define CAR_SERVO_KI            (0.0f)
#define CAR_SERVO_KD            (0.0f)
#define CAR_SERVO_IMAX          (20.0f)     // 积分限幅
#define CAR_SERVO_MIDDLE_PWM    (780)       // 舵机中值 / 左极限 / 右极限 pwm
#define CAR_SERVO_MAX_PWM       (862)
#define CAR_SERVO_MIN_PWM       (694)

#define CAR_BASE_DUTY           (2500)      // 基础电机占空比 0~10000
#define CAR_DIFF_GAIN           (0.15f)     // 打角差速强度，0 = 不差速；若左右差速方向反了改成负值
#define CAR_DIRECTION_FORWARD   (1)         // direction_set()：非 0 前进，0 后退

#define CAR_TRACK_ROW_START     (MT9V03X_H / 2)    // 参与计算的行：图像下半部分（近处）
#define CAR_TRACK_ROW_END       (MT9V03X_H - 1)    // 最下面几行常被车头遮挡，跳过
#define CAR_MIN_VALID_ROWS      (8)         // 少于这么多有效行认为丢线，保持上一帧目标
#define CAR_FILTER_ALPHA        (0.6f)      // target_middle 一阶低通系数，0~1，越小越平滑
#define CAR_TARGET_TIMEOUT      (50)        // 连续 50 个中断(约 500ms)没有有效目标就停车保护
#define CAR_SHOW_TRACK          (1)         // 1 = 在屏幕上画边界/中线（调试用），比赛时改 0 省时间
//====================================================可调参数====================================================

//====================================================引脚分配====================================================
// 与 cpu0_main.c 现有接线一致；舵机固定 ATOM1_CH1_P33_9（在 servo_control_init 内部）
#define CAR_MOTOR_L_PWM         ATOM0_CH0_P21_2
#define CAR_MOTOR_L_DIR         P21_3
#define CAR_MOTOR_R_PWM         ATOM0_CH2_P21_4
#define CAR_MOTOR_R_DIR         P21_5
//====================================================引脚分配====================================================

void  car_init(void);
float car_image_process(void);
void  car_control_isr(void);

void  car_set_speed(int duty);
void  car_run_enable(uint8 enable);
float car_get_target_middle(void);

#endif /* CODE_CAR_CONTROL_H_ */
