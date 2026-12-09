/*********************************************************************************************************************
* zf_image_otsu - Otsu (maximum between-class variance) binarisation for 8-bit grayscale camera frames.
* Written for the SEEKFREE TC264 opensource library, but it only needs zf_common_typedef.h,
* so it works with mt9v03x_image, ov7725_image or any flat uint8 grayscale buffer.
*
* Output convention: one byte per pixel.
*   pixel >= threshold  -> OTSU_BIN_WHITE_VALUE (bright / background)
*   pixel <  threshold  -> OTSU_BIN_BLACK_VALUE (dark / line)
*
* Typical usage with the MT9V03X camera:
*
*   uint8 bin_image[MT9V03X_H][MT9V03X_W];
*   uint8 threshold;
*
*   if(mt9v03x_finish_flag)
*   {
*       mt9v03x_finish_flag = 0;
*       threshold = otsu_binary_image(&mt9v03x_image[0][0], &bin_image[0][0], MT9V03X_W, MT9V03X_H);
*       // bin_image[row][col] is now 0 (black) or 255 (white)
*   }
*
* Notes:
*   1. Run it after a frame is complete, not while the DMA is still filling the image buffer.
*   2. In-place binarisation is allowed: src and dst may point to the same buffer.
*   3. No floating point is used, so the whole frame costs one histogram pass plus one compare pass.
********************************************************************************************************************/

#ifndef _zf_image_otsu_h_
#define _zf_image_otsu_h_

#include "zf_common_typedef.h"

//====================================================User configuration====================================================
// Set OTSU_BIN_WHITE_VALUE to 1 when the caller expects a 0/1 image instead of a 0/255 image.
#define OTSU_BIN_BLACK_VALUE        (0)
#define OTSU_BIN_WHITE_VALUE        (255)

// Default polarity used by otsu_binary_image() / otsu_binary_image_roi().
// Set to 1 when dark pixels should be white in the output array.
#define OTSU_INVERSE_OUTPUT         (0)

// Frames larger than this are sub-sampled while building the histogram.
// 65535 matches the image size limit of the SEEKFREE camera drivers.
#define OTSU_MAX_SAMPLE_PIXELS      (65535)
//====================================================User configuration====================================================

//====================================================Function declaration================================================
// Calculate the Otsu threshold of a flat grayscale buffer. Returns 0..255.
uint8   otsu_get_threshold           (const uint8 *gray, uint32 pixel_count);

// Calculate the Otsu threshold using only a rectangular region of a width*height image.
// Out-of-range ROI parameters are clamped; an empty ROI falls back to the full frame.
uint8   otsu_get_threshold_roi       (const uint8 *gray, uint32 width, uint32 height,
                                      uint32 x0, uint32 y0, uint32 roi_w, uint32 roi_h);

// Binarise pixel_count bytes with a caller supplied threshold. invert = 1 swaps black and white.
void    otsu_apply_threshold         (const uint8 *src, uint8 *dst, uint32 pixel_count, uint8 threshold, uint8 invert);

// Auto threshold + binarise the whole frame. Returns the threshold that was used.
uint8   otsu_binary_image            (const uint8 *src, uint8 *dst, uint32 width, uint32 height);

// Same as otsu_binary_image(), but the polarity is chosen at run time.
uint8   otsu_binary_image_ex         (const uint8 *src, uint8 *dst, uint32 width, uint32 height, uint8 invert);

// Auto threshold on the ROI only, then binarise the whole frame. Returns the threshold that was used.
uint8   otsu_binary_image_roi        (const uint8 *src, uint8 *dst, uint32 width, uint32 height,
                                      uint32 x0, uint32 y0, uint32 roi_w, uint32 roi_h);

// Pack a one-byte-per-pixel binary image into an MSB-first bit image (row stride = (width+7)/8).
// white_value tells the function which byte value represents the "white" pixel.
// SEEKFREE display helpers expect a width that is a multiple of 8.
void    otsu_binary_to_packed        (const uint8 *binary, uint8 *packed, uint32 width, uint32 height,
                                      uint8 white_value);
//====================================================Function declaration================================================

//====================================================Convenience macro====================================================
// Shortcut for the SEEKFREE MT9V03X camera. Only available when its header was included.
// Usage: uint8 threshold = OTSU_BINARY_MT9V03X(bin_image);
#if defined(MT9V03X_W) && defined(MT9V03X_H)
#define OTSU_BINARY_MT9V03X(dst)    otsu_binary_image((const uint8 *)mt9v03x_image, (uint8 *)(dst), MT9V03X_W, MT9V03X_H)
#endif
//====================================================Convenience macro====================================================

#endif
