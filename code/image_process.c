/*
 * image_process.c
 *
 *  Created on: 2026年12月10日
 *      Author: wu
 */
#include "image_process.h"
#include "state_detect.h"       // specs_show() 需要 track_spec 的完整定义（只在本 .c 包含，不构成头文件环）

/*
 * 图像坐标 -> 屏幕坐标（线性缩放，整数运算）
 * 说明：ips114_width_max / ips114_height_max 在 ips114_init() 中按显示方向设置，
 *       默认竖屏为 240 x 135，横屏为 135 x 240。
 */
static uint16 mt_x_to_ips(uint16 x)
{
    return (uint16)((uint32)x * ips114_width_max / MT9V03X_W);
}

static uint16 mt_y_to_ips(uint16 y)
{
    return (uint16)((uint32)y * ips114_height_max / MT9V03X_H);
}

/*
 * 总钻风摄像头初始化
 * 参数：
 * exposure_time:摄像头曝光时间，详见mt9v03x库
 * 示例：
 * image_init(100);
 */
void image_init(uint16 exposure_time)
{
    mt9v03x_init();
    ips114_init();
    mt9v03x_set_exposure_time(exposure_time);
}

/*
 * 大津法图像二值化,回显
 * 参数：
 * dest_image:目标图像存储数组 uint8 dest_image[MT9V03X_H][MT9V03X_W]
 * 示例：
 * uint8 bin_image[MT9V03X_H][MT9V03X_W];
 * otsu_binarization(bin_image);
 */
void otsu_binarization(uint8 dest_image[MT9V03X_H][MT9V03X_W])
{
    uint8 *dst = &dest_image[0][0];

    otsu_binary_image(&mt9v03x_image[0][0], dst, MT9V03X_W, MT9V03X_H);
    ips114_show_gray_image(0, 0, dst, MT9V03X_W, MT9V03X_H,
                           ips114_width_max, ips114_height_max, 0);
}

/*
 * 图像坐标转屏幕坐标画点
 * 参数：
 * x:图像上的横坐标
 * y:图像上的纵坐标
 * color:rgb565颜色
 */
void mt9v03x_draw_pixel(uint16 x, uint16 y, const uint16 color)
{
    uint16 x0, x1, y0, y1, i, j;

    if (x >= MT9V03X_W || y >= MT9V03X_H) return;

    x0 = mt_x_to_ips(x);
    x1 = (x + 1 < MT9V03X_W) ? mt_x_to_ips((uint16)(x + 1)) : ips114_width_max;
    y0 = mt_y_to_ips(y);
    y1 = (y + 1 < MT9V03X_H) ? mt_y_to_ips((uint16)(y + 1)) : ips114_height_max;

    /* 缩小显示时相邻两个图像坐标可能映射到同一个屏幕坐标，至少画一个点 */
    if (x1 <= x0) x1 = x0 + 1;
    if (y1 <= y0) y1 = y0 + 1;

    for (j = y0; j < y1; j++)
        for (i = x0; i < x1; i++)
            ips114_draw_point(i, j, color);
}

/*
 * 扫线找赛道边界，同时计算中点
 * 参数：
 * image:二值化后图像 uint8 image[MT9V03X_H][MT9V03X_W]
 * track:赛道信息存储结构体
 */
track_info scan_track(const uint8 image[MT9V03X_H][MT9V03X_W], track_info *track)
{
    int i, j;
    boolean track_avaliable = TRUE;
    track->valid_track_count = 0;

    for (i = MT9V03X_H - 1; i >= 0 ; i--)
    {
        int widest_gap = 0;
        int has_black = 0;

        /* Default to an invalid pair when this row contains no road gap. */
        track->left_border[i]  = MT9V03X_W / 2;
        track->right_border[i] = MT9V03X_W / 2 - 1;

        /*
         * Search the whole row for white gaps enclosed by black pixels.
         * The widest bounded gap is the road interior, even when it is
         * shifted away from the image center.
         */
        for (j = 0; j < MT9V03X_W; )
        {
            int gap_start;
            int gap_end;
            int gap_width;

            if (image[i][j] == OTSU_BIN_BLACK_VALUE)
            {
                has_black = 1;
                j++;
                continue;
            }

            gap_start = j;
            while (j < MT9V03X_W && image[i][j] != OTSU_BIN_BLACK_VALUE)
            {
                j++;
            }
            gap_end = j - 1;

            /* A road segment may extend beyond the image at either edge. */
            if (gap_start > 0 || j < MT9V03X_W)
            {
                gap_width = gap_end - gap_start + 1;
                if (gap_width > widest_gap && gap_width > 8)
                {
                    widest_gap = gap_width;
                    track->left_border[i] = gap_start;
                    track->right_border[i] = gap_end;
                }
            }
        }

        if (!has_black)
        {
            /* An all-white row is valid and indicates that both borders are lost. */
            track->left_border[i] = 0;
            track->right_border[i] = MT9V03X_W - 1;
        }

        if ((widest_gap > 1 || !has_black) && track_avaliable){
            track->valid_track_count++;
        }else{
            track_avaliable = FALSE;
        }

        track->midline[i] = (float)(track->left_border[i] + track->right_border[i]) / 2.0f;
    }
    return *track;
}
/*
 * 赛道信息回显屏幕
 * 参数：
 * track:赛道信息存储结构体
 */
void track_show(track_info *track)
{
    for(int i = 0; i < MT9V03X_H; i++){
        /* 全部显式转换为 uint16，避免 int/float/enum 隐式收窄触发 ctc W560 */
        mt9v03x_draw_pixel((uint16)track->left_border[i],  (uint16)i, (uint16)RGB565_RED);
        mt9v03x_draw_pixel((uint16)track->right_border[i], (uint16)i, (uint16)RGB565_BLUE);
        /* midline 是 float，+0.5 再做截断相当于四舍五入 */
        mt9v03x_draw_pixel((uint16)(track->midline[i] + 0.5f), (uint16)i, (uint16)RGB565_GREEN);
    }
}
void specs_show(track_spec *specs)
{
    ips114_show_int(0, 0, specs->left_border_lost, 2);
    ips114_show_int(200, 0, specs->right_border_lost, 2);
}
