/*
 * car_control.c
 *
 *  Created on: 2026年12月18日
 *      Author: wu
 */
#include "car_control.h"

// 整车共享状态：默认数据段按 LCF_DEFAULT_HOST=LCF_CPU1 落在 dsram1（CPU1 DSPR），
// 图像处理在 CPU1 上跑最快，CPU0 的 PIT 中断经全局地址也能访问。
int         pit_cycle_ms = 100;                      // pit中断周期，以毫秒计
volatile float target_center = 0.0f;
uint8       bin_image[MT9V03X_H][MT9V03X_W];
track_info  track;
track_spec  track_specs;
volatile car_state car_state_now = normal;

/*
 * 整车初始化
 */
void car_init(servo_pid_param *servo_param)
{
    motor_init(ATOM0_CH0_P21_2, P21_3, ATOM0_CH2_P21_4, P21_5);
    image_init(100);
    pit_ms_init(CCU60_CH0, (uint32)pit_cycle_ms);
    servo_init(ATOM1_CH1_P33_9);
    //蜂鸣器初始化（非阻塞，之后调用 beep(count, duration) 即可）
    buzzer_init();
}

/*
 * 按地形得出控制参数
 */
float car_image_center_process(void)
{
    otsu_binarization(bin_image);
    (void)scan_track(bin_image, &track);
    if (car_state_now == normal){
        state_detect_from_normal(&car_state_now, &track_specs, &track);
        float midline_sum = 0;
        for (int i = MT9V03X_H - 1;i >= MT9V03X_H - track.valid_track_count; i--){
            midline_sum += track.midline[i];
        }
        target_center = midline_sum / track.valid_track_count;

    }
    track_show(&track);
    specs_show(&track_specs);
    return target_center;
}

/*
 * 小车控制执行
 */
void car_control(void)
{
    if (car_state_now == normal){
        motor_speed(1500);
    }else{
        motor_speed(0);
    }

    servo_set(780 - 2 * (target_center - 93.5f));
}
