/*
 * state_detect.c
 *
 *  Created on: 2026年12月18日
 *      Author: wu
 */
#include "state_detect.h"

/*
 * 边界丢失检测
 * 在track_spec里统计丢失的段数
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
        if (track_info->right_border[i] == MT9V03X_W - 2){
            if (!last_lost_r){
                track_spec->right_border_lost++;
            }
            last_lost_r = TRUE;
        }else{
            last_lost_r = FALSE;
        }
    }
}
/*
 * 前方有路检测
 */
boolean is_road_ahead(track_spec *track_specs, track_info *track, int threshold)
{
    if (track->valid_track_count <= threshold){
        track_specs->road_ahead = FALSE;
    }else{
        track_specs->road_ahead = TRUE;
    }
    return track_specs->road_ahead;
}
/*
 * 斑马线检测
 */
boolean is_zebra_line(const uint8 image[MT9V03X_H][MT9V03X_W], car_state *state, uint8 row, int threshold)
{
    int bw_flip_count = 0;
    boolean detected = FALSE;               // 不要与枚举常量 zebra_line 同名，否则会遮蔽它

    if (row >= MT9V03X_H) return FALSE;

    int last_px_color = image[row][0];      // 用本行第一个像素做基准，避免起点被算成一次跳变
    for (int i = 1; i < MT9V03X_W; i++){
        if (image[row][i] != last_px_color){
            bw_flip_count++;
        }
        last_px_color = image[row][i];
    }
    if (bw_flip_count >= threshold){
        detected = TRUE;
        *state = zebra_line;                // 写回枚举状态，而不是给指针本身赋值
    }
    return detected;
}
