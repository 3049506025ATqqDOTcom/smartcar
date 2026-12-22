/*
 * state_detect.h
 *
 *  Created on: 2026年12月18日
 *      Author: wu
 */

#ifndef CODE_STATE_DETECT_H_
#define CODE_STATE_DETECT_H_

#include "zf_common_typedef.h"
#include "car_control.h"
#include "zf_driver_gpio.h"
#include "buzzer.h"

typedef struct
{
        int left_border_lost;
        int right_border_lost;
        boolean road_ahead;                     // 逻辑量用 TRUE / FALSE 赋值（TC264 库无 bool 类型）

}track_spec;

void border_lost_detect(track_spec *track_spec, track_info *track_info);


#endif /* CODE_STATE_DETECT_H_ */
