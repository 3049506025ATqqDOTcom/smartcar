/*
 * image_process.c
 *
 *  Created on: 2026年12月10日
 *      Author: wu
 */
#include "image_process.h"
/*
 * 总钻风摄像头初始化
 * 参数：
 * exposure_time:摄像头曝光时间，详见mt9v03x库
 * 示例：
 * camera_mt9v03xinit(100);
 */
void camera_mt9v03x_init(uint16 exposure_time)
{
    mt9v03x_init();
    mt9v03x_set_exposure_time(exposure_time);
}

/*
 * 图像二值化
 */



