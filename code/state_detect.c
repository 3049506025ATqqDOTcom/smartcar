/*
 * state_detect.c
 *
 *  Created on: 2026年12月18日
 *      Author: wu
 */
#include "state_detect.h"
#include "car_control.h"        // extern bin_image[][] 等整车共享变量（只在本 .c 包含，不构成头文件环）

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
    for (int i = MT9V03X_H - 1; i > 10; i--){
        if (track_info->left_border[i] == 0){
            if (!last_lost_l){
                track_spec->left_border_lost++;
            }
            last_lost_l = TRUE;
        }else{
            last_lost_l = FALSE;
        }
        // 摄像头最右一列恒为黑线：scan_track() 从中间向右扫时最迟在 j=W-1 命中，
        // 于是"没找到赛道右边界"实际写成 right_border = j-1 = W-2（不是缺省值 W-1）。
        if (track_info->right_border[i] >= MT9V03X_W - 2){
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
boolean is_zebra_line(const uint8 image[MT9V03X_H][MT9V03X_W], volatile car_state *state, uint8 row, int threshold)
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
/*
 * 一般状态下的车状态检测
 */
car_state state_detect_from_normal(volatile car_state *state, track_spec *track_specs, track_info *track)
{
    if(is_zebra_line(bin_image, state, 115, 8)){//斑马线是起点和终点线
        *state = zebra_line;
        beep(5, 100);
        return zebra_line;
    }
    border_lost_detect(track_specs, track);
    if (is_road_ahead(track_specs, track, 110)){
        if (track_specs->left_border_lost == 1 && track_specs->right_border_lost == 1){
            *state = cross;
            beep(3,100);
            return cross;
        }else if(track_specs->left_border_lost == 2 && track_specs->right_border_lost == 0){
            *state = ring_prep;
            beep(4,100);
            return ring_prep;
        }else{
            *state = normal;
            return normal;
        }
    }else{
        if(track_specs->left_border_lost == 1 || track_specs->right_border_lost == 1){
            *state = turn;
            beep(2,100);
            return turn;
        }
        if (!is_road_ahead(track_specs, track, 1)){
            *state = out;
            beep(1, 400);              // 原 gpio_set_level 在 return 之后是死代码，且常拉高会与蜂鸣器状态机冲突
            return out;
        }
    }
    return *state;
}
