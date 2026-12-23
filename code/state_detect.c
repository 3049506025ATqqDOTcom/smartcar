/*
 * state_detect.c
 *
 *  Created on: 2026年12月18日
 *      Author: wu
 */
#include "state_detect.h"

/*
 * 边界丢失检测
 */
void border_lost_detect(track_spec *track_spec, track_info *track_info)
{
    track_spec->left_border_lost = 0;
    track_spec->right_border_lost = 0;
    boolean last_lost_l = FALSE;
    boolean last_lost_r = FALSE;
    for (int i = 0; i < MT9V03X_H; i++){
        if (track_info->left_border[i] == 0){
            if (!last_lost_l){
                track_spec->left_border_lost++;
            }
            last_lost_l = TRUE;
        }else{
            last_lost_l = FALSE;
        }
        if (track_info->right_border[i] >= MT9V03X_W - 2){
            if (!last_lost_r){
                track_spec->right_border_lost++;
            }
            last_lost_r = TRUE;
        }else{
            last_lost_r = FALSE;
        }
    }
    if (track_spec->right_border_lost != 0){
        gpio_set_level(P11_11, 1);
    }else{
        gpio_set_level(P11_11, 0);
    }
}
