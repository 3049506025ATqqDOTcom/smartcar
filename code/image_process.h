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

typedef struct
{
    int left_border[MT9V03X_H];
    int midline[MT9V03X_H];
    int right_border[MT9V03X_H];
}track_info;




#endif /* CODE_IMAGE_PROCESS_H_ */
