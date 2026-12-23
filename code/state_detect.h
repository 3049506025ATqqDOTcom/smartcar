/*
 * state_detect.h
 *
 *  Created on: 2026年12月18日
 *      Author: wu
 */

#ifndef CODE_STATE_DETECT_H_
#define CODE_STATE_DETECT_H_

#include "zf_common_typedef.h"
#include "image_process.h"      // track_info / MT9V03X_H / MT9V03X_W
#include "zf_driver_gpio.h"
#include "buzzer.h"


// 状态枚举放在本模块（car_control.h 会包含本头文件），避免 state_detect.h 与
// car_control.h 互相包含造成 car_state 在声明原型时还未定义。
typedef enum
{
    normal,//正常
    cross, //十字
    ring_prep, //环岛准备
    before_ring, //进环岛
    ring, //环岛
    zebra_line, //斑马线
    turn, //转弯
    curve, //曲线
    out, //赛道外

}car_state;

// 带结构体标签，便于 image_process.h 只做前向声明而不必包含本头文件
typedef struct track_spec
{
        int left_border_lost;
        int right_border_lost;
        boolean road_ahead;                     // 逻辑量用 TRUE / FALSE 赋值（TC264 库无 bool 类型）

}track_spec;

void border_lost_detect(track_spec *track_spec, track_info *track_info);
boolean is_road_ahead(track_spec *track_specs, track_info *track, int threshold);
// car_state_now 是 volatile（CPU0 中断 / CPU1 主循环共享），状态指针需保留 volatile 限定
boolean is_zebra_line(const uint8 image[MT9V03X_H][MT9V03X_W], volatile car_state *state, uint8 row, int threshold);
car_state state_detect_from_normal(volatile car_state *state, track_spec *track_specs, track_info *track);


#endif /* CODE_STATE_DETECT_H_ */
