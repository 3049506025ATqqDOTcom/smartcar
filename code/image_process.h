/*
 * image_process.h
 *
 *  Created on: 2026年12月10日
 *      Author: wu
 */

#ifndef CODE_IMAGE_PROCESS_H_
#define CODE_IMAGE_PROCESS_H_
#include "zf_common_typedef.h"
#include "zf_device_mt9v03x.h"
#include "zf_device_ips114.h"
#include "zf_image_otsu.h"
#include "zf_common_font.h"
// 不要在此包含 state_detect.h：state_detect.h 已包含本头文件，互相包含会让
// track_info 在 state_detect.h 的函数原型处尚未定义。这里只做前向声明。
struct track_spec;

typedef struct
{
    int left_border[MT9V03X_H];
    float midline[MT9V03X_H];
    int right_border[MT9V03X_H];
    int valid_track_count;
}track_info;

void image_init(uint16 exposure_time);
void otsu_binarization(uint8 dest_image[MT9V03X_H][MT9V03X_W]);
void mt9v03x_draw_pixel(uint16 x, uint16 y, const uint16 color);
track_info scan_track(const uint8 image[MT9V03X_H][MT9V03X_W], track_info *track);
void track_show(track_info *track);
void specs_show(struct track_spec *specs);

#endif /* CODE_IMAGE_PROCESS_H_ */
