/*********************************************************************************************************************
* zf_image_otsu - Otsu binarisation for 8-bit grayscale camera frames.
* SEEKFREE TC264 opensource library compatible. All arithmetic is integer arithmetic.
********************************************************************************************************************/

#include "string.h"
#include "zf_image_otsu.h"

//-------------------------------------------------------------------------------------------------------------------
// Build a 256-bin histogram from a flat buffer.
// Large frames are sub-sampled so that "total" never exceeds OTSU_MAX_SAMPLE_PIXELS,
// which keeps the uint64 between-class-variance product free of overflow.
//-------------------------------------------------------------------------------------------------------------------
static void otsu_histogram_flat (const uint8 *gray, uint32 count, uint32 *hist, uint32 *samples)
{
    uint32 step;
    uint32 i;
    uint32 total = 0;

    memset(hist, 0, 256 * sizeof(uint32));

    if((NULL == gray) || (0 == count))
    {
        *samples = 0;
        return;
    }

    step = (count + OTSU_MAX_SAMPLE_PIXELS - 1) / OTSU_MAX_SAMPLE_PIXELS;
    if(step < 1)
    {
        step = 1;
    }

    for(i = 0; i < count; i += step)
    {
        hist[gray[i]] ++;
        total ++;
    }

    *samples = total;
}

//-------------------------------------------------------------------------------------------------------------------
// Build a 256-bin histogram from a rectangular region of a width*height image.
//-------------------------------------------------------------------------------------------------------------------
static void otsu_histogram_roi (const uint8 *gray, uint32 width, uint32 height,
                                uint32 x0, uint32 y0, uint32 roi_w, uint32 roi_h,
                                uint32 *hist, uint32 *samples)
{
    uint32 roi_count;
    uint32 step;
    uint32 cursor = 0;
    uint32 total = 0;
    uint32 x, y;

    memset(hist, 0, 256 * sizeof(uint32));

    if((NULL == gray) || (0 == width) || (0 == height))
    {
        *samples = 0;
        return;
    }

    // An empty or out-of-range ROI falls back to the whole frame.
    if((0 == roi_w) || (0 == roi_h) || (x0 >= width) || (y0 >= height))
    {
        x0 = 0;
        y0 = 0;
        roi_w = width;
        roi_h = height;
    }

    if(roi_w > width - x0)
    {
        roi_w = width - x0;
    }
    if(roi_h > height - y0)
    {
        roi_h = height - y0;
    }

    roi_count = roi_w * roi_h;
    step = (roi_count + OTSU_MAX_SAMPLE_PIXELS - 1) / OTSU_MAX_SAMPLE_PIXELS;
    if(step < 1)
    {
        step = 1;
    }

    for(y = y0; y < y0 + roi_h; y ++)
    {
        const uint8 *row = gray + y * width;
        for(x = x0; x < x0 + roi_w; x ++)
        {
            if((cursor ++ % step) == 0)
            {
                hist[row[x]] ++;
                total ++;
            }
        }
    }

    *samples = total;
}

//-------------------------------------------------------------------------------------------------------------------
// Select the threshold that maximises the between-class variance.
// Class means are kept in Q8 fixed point, so no floating point unit is required.
// For total <= 65535: (w0*w1) <= ~1.07e9 and diff^2 <= ~4.26e9, the product fits in uint64.
// When several adjacent thresholds tie (well separated classes), the middle of that
// plateau is returned instead of its first edge, which avoids misclassifying pixels
// that sit exactly on the boundary of the dark class.
//-------------------------------------------------------------------------------------------------------------------
static uint8 otsu_threshold_from_hist (const uint32 *hist, uint32 total)
{
    uint64 sum_total = 0;
    uint64 w0 = 0;
    uint64 sum0 = 0;
    uint64 best_score = 0;
    uint32 plateau_start = 0;
    uint32 plateau_end = 0;
    uint8  valid_split = 0;
    uint32 t;

    if(0 == total)
    {
        return 0;
    }

    for(t = 0; t < 256; t ++)
    {
        sum_total += (uint64)t * hist[t];
    }

    for(t = 0; t < 256; t ++)
    {
        uint64 w1;
        uint64 mean0;
        uint64 mean1;
        uint64 diff;
        uint64 score;

        w0 += hist[t];
        sum0 += (uint64)t * hist[t];
        w1 = (uint64)total - w0;

        if((0 == w0) || (0 == w1))
        {
            continue;
        }

        // Q8 class means, rounded to the nearest value.
        mean0 = (sum0 * 256 + w0 / 2) / w0;
        mean1 = ((sum_total - sum0) * 256 + w1 / 2) / w1;
        diff = (mean0 > mean1) ? (mean0 - mean1) : (mean1 - mean0);

        // Between-class variance scaled by 65536, w0*w1*(mean0-mean1)^2.
        score = (w0 * w1) * (diff * diff);

        if((0 == valid_split) || (score > best_score))
        {
            // A new maximum starts a new plateau.
            valid_split = 1;
            best_score = score;
            plateau_start = t;
            plateau_end = t;
        }
        else if((score == best_score) && (t == plateau_end + 1))
        {
            // Perfectly separated classes produce a whole valley of equal scores.
            // Keep extending the contiguous plateau so the middle can be selected.
            plateau_end = t;
        }
    }

    if(0 == valid_split)
    {
        // Uniform frame: keep a dark frame dark, a saturated bright frame bright.
        uint64 mean = (sum_total + total / 2) / total;
        return (uint8)((mean >= 255) ? 255 : (mean + 1));
    }

    // The middle of the plateau gives the largest margin to both classes.
    return (uint8)((plateau_start + plateau_end + 1) / 2);
}

//-------------------------------------------------------------------------------------------------------------------
// Public: threshold of a flat grayscale buffer.
//-------------------------------------------------------------------------------------------------------------------
uint8 otsu_get_threshold (const uint8 *gray, uint32 pixel_count)
{
    uint32 hist[256];
    uint32 samples;

    otsu_histogram_flat(gray, pixel_count, hist, &samples);
    return otsu_threshold_from_hist(hist, samples);
}

//-------------------------------------------------------------------------------------------------------------------
// Public: threshold of a rectangular region.
//-------------------------------------------------------------------------------------------------------------------
uint8 otsu_get_threshold_roi (const uint8 *gray, uint32 width, uint32 height,
                              uint32 x0, uint32 y0, uint32 roi_w, uint32 roi_h)
{
    uint32 hist[256];
    uint32 samples;

    otsu_histogram_roi(gray, width, height, x0, y0, roi_w, roi_h, hist, &samples);
    return otsu_threshold_from_hist(hist, samples);
}

//-------------------------------------------------------------------------------------------------------------------
// Public: apply a known threshold. src and dst may be the same buffer.
//-------------------------------------------------------------------------------------------------------------------
void otsu_apply_threshold (const uint8 *src, uint8 *dst, uint32 pixel_count, uint8 threshold, uint8 invert)
{
    uint8 black = OTSU_BIN_BLACK_VALUE;
    uint8 white = OTSU_BIN_WHITE_VALUE;
    uint8 temp;
    uint32 i;

    if((NULL == src) || (NULL == dst))
    {
        return;
    }

    if(invert)
    {
        temp = black;
        black = white;
        white = temp;
    }

    for(i = 0; i < pixel_count; i ++)
    {
        dst[i] = (src[i] >= threshold) ? white : black;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// Public: auto threshold + binarise with run-time polarity. Returns the threshold.
//-------------------------------------------------------------------------------------------------------------------
uint8 otsu_binary_image_ex (const uint8 *src, uint8 *dst, uint32 width, uint32 height, uint8 invert)
{
    uint32 pixel_count = width * height;
    uint8 threshold;

    if((NULL == src) || (NULL == dst) || (0 == pixel_count))
    {
        return 0;
    }

    threshold = otsu_get_threshold(src, pixel_count);
    otsu_apply_threshold(src, dst, pixel_count, threshold, invert);
    return threshold;
}

//-------------------------------------------------------------------------------------------------------------------
// Public: auto threshold + binarise with the polarity configured in the header.
//-------------------------------------------------------------------------------------------------------------------
uint8 otsu_binary_image (const uint8 *src, uint8 *dst, uint32 width, uint32 height)
{
    return otsu_binary_image_ex(src, dst, width, height, OTSU_INVERSE_OUTPUT);
}

//-------------------------------------------------------------------------------------------------------------------
// Public: auto threshold on the ROI only, then binarise the whole frame.
//-------------------------------------------------------------------------------------------------------------------
uint8 otsu_binary_image_roi (const uint8 *src, uint8 *dst, uint32 width, uint32 height,
                             uint32 x0, uint32 y0, uint32 roi_w, uint32 roi_h)
{
    uint32 pixel_count = width * height;
    uint8 threshold;

    if((NULL == src) || (NULL == dst) || (0 == pixel_count))
    {
        return 0;
    }

    threshold = otsu_get_threshold_roi(src, width, height, x0, y0, roi_w, roi_h);
    otsu_apply_threshold(src, dst, pixel_count, threshold, OTSU_INVERSE_OUTPUT);
    return threshold;
}

//-------------------------------------------------------------------------------------------------------------------
// Public: pack one-byte-per-pixel binary data into MSB-first bits (bit7 = first pixel of the row).
//-------------------------------------------------------------------------------------------------------------------
void otsu_binary_to_packed (const uint8 *binary, uint8 *packed, uint32 width, uint32 height,
                            uint8 white_value)
{
    uint32 row_bytes = (width + 7) / 8;
    uint32 x, y;

    if((NULL == binary) || (NULL == packed) || (0 == width) || (0 == height))
    {
        return;
    }

    memset(packed, 0, row_bytes * height);

    for(y = 0; y < height; y ++)
    {
        const uint8 *src_row = binary + y * width;
        uint8 *dst_row = packed + y * row_bytes;
        for(x = 0; x < width; x ++)
        {
            if(src_row[x] == white_value)
            {
                dst_row[x >> 3] |= (uint8)(0x80 >> (x & 7));
            }
        }
    }
}
