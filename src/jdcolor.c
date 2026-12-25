/*
 * jdcolor.c
 *
 * This file was part of the Independent JPEG Group's software:
 * Copyright (C) 1991-1997, Thomas G. Lane.
 * Modified 2011 by Guido Vollbeding.
 * libjpeg-turbo Modifications:
 * Copyright 2009 Pierre Ossman <ossman@cendio.se> for Cendio AB
 * Copyright (C) 2009, 2011-2012, 2014-2015, 2022, 2024-2025, D. R. Commander.
 * Copyright (C) 2013, Linaro Limited.
 * For conditions of distribution and use, see the accompanying README.ijg
 * file.
 *
 * This file contains output colorspace conversion routines.
 */

#define JPEG_INTERNALS
#include "jinclude.h"
#include "jpeglib.h"
#if J_SIMD_ENABLED
#include "../simd/jsimd.h"
#endif
#include "jsamplecomp.h"

/* The common record is the ABI prefix of jpeg_decompress_struct. */
J_UNSAFE static INLINE j_common_ptr
jdcolor_common(j_decompress_ptr cinfo)
{
  return (j_common_ptr)cinfo;
}

#undef ERREXIT
#define ERREXIT(cinfo, code) \
  ((cinfo)->err->msg_code = (code), \
   (*(cinfo)->err->error_exit) (jdcolor_common(cinfo)))
#undef ERREXIT1
#define ERREXIT1(cinfo, code, p1) \
  ((cinfo)->err->msg_code = (code), \
   (cinfo)->err->msg_parm.i[0] = (p1), \
   (*(cinfo)->err->error_exit) (jdcolor_common(cinfo)))


#if BITS_IN_JSAMPLE != 16 || defined(D_LOSSLESS_SUPPORTED)

/* Private subobject */

typedef struct {
  struct jpeg_color_deconverter pub; /* public fields */

#if BITS_IN_JSAMPLE != 16
  /* Private state for YCC->RGB conversion */
  int *Cr_r_tab;                /* => table for Cr to R conversion */
  int *Cb_b_tab;                /* => table for Cb to B conversion */
  JLONG *Cr_g_tab;              /* => table for Cr to G conversion */
  JLONG *Cb_g_tab;              /* => table for Cb to G conversion */

  /* Private state for RGB->Y conversion */
  JLONG *rgb_y_tab;             /* => table for RGB to Y conversion */
#endif
} my_color_deconverter;

typedef my_color_deconverter *my_cconvert_ptr;

#ifdef __SAFE_C__
typedef _JSAMPROW * __bidi_indexable jdcolor_rows_view;
typedef _JSAMPARRAY * __bidi_indexable jdcolor_planes_view;
typedef _JSAMPLE * __bidi_indexable jdcolor_samples_view;
typedef void * __bidi_indexable jdcolor_bytes_view;
typedef int * __bidi_indexable jdcolor_int_view;
typedef JLONG * __bidi_indexable jdcolor_long_view;
typedef jpeg_component_info * __bidi_indexable jdcolor_component_view;
#else
typedef _JSAMPROW *jdcolor_rows_view;
typedef _JSAMPARRAY *jdcolor_planes_view;
typedef _JSAMPLE *jdcolor_samples_view;
typedef void *jdcolor_bytes_view;
typedef int *jdcolor_int_view;
typedef JLONG *jdcolor_long_view;
typedef jpeg_component_info *jdcolor_component_view;
#endif

J_UNSAFE static INLINE my_cconvert_ptr
jdcolor_cconvert(j_decompress_ptr cinfo)
{
  return (my_cconvert_ptr)cinfo->cconvert;
}

/* The reverse cast restores the public ABI-prefix pointer. */
J_UNSAFE static INLINE struct jpeg_color_deconverter *
jdcolor_pub(my_cconvert_ptr cconvert)
{
  return (struct jpeg_color_deconverter *)cconvert;
}

/* Allocator results contain no pointers except the private ABI prefix. */
J_UNSAFE static INLINE my_cconvert_ptr
jdcolor_converter_from_void(void *p)
{
  return (my_cconvert_ptr)p;
}

/* Table elements are scalar; callers forge their actual extents. */
J_UNSAFE static INLINE int *
jdcolor_int_from_void(void *p)
{
  return (int *)p;
}

/* Table elements are scalar; callers forge their actual extents. */
J_UNSAFE static INLINE JLONG *
jdcolor_long_from_void(void *p)
{
  return (JLONG *)p;
}

LOCAL(void *)
jdcolor_alloc(j_decompress_ptr cinfo, size_t size)
{
  if (cinfo->mem == NULL)
    J_SAFE_ABORT();
  return (*cinfo->mem->alloc_small) (jdcolor_common(cinfo), JPOOL_IMAGE,
                                     size);
}


/**************** YCbCr -> RGB conversion: most common case **************/
/****************   RGB -> Y   conversion: less common case **************/

/*
 * YCbCr is defined per CCIR 601-1, except that Cb and Cr are
 * normalized to the range 0.._MAXJSAMPLE rather than -0.5 .. 0.5.
 * The conversion equations to be implemented are therefore
 *
 *      R = Y                + 1.40200 * Cr
 *      G = Y - 0.34414 * Cb - 0.71414 * Cr
 *      B = Y + 1.77200 * Cb
 *
 *      Y = 0.29900 * R + 0.58700 * G + 0.11400 * B
 *
 * where Cb and Cr represent the incoming values less _CENTERJSAMPLE.
 * (These numbers are derived from TIFF 6.0 section 21, dated 3-June-92.)
 *
 * To avoid floating-point arithmetic, we represent the fractional constants
 * as integers scaled up by 2^16 (about 4 digits precision); we have to divide
 * the products by 2^16, with appropriate rounding, to get the correct answer.
 * Notice that Y, being an integral input, does not contribute any fraction
 * so it need not participate in the rounding.
 *
 * For even more speed, we avoid doing any multiplications in the inner loop
 * by precalculating the constants times Cb and Cr for all possible values.
 * For 8-bit samples this is very reasonable (only 256 entries per table);
 * for 12-bit samples it is still acceptable.  It's not very reasonable for
 * 16-bit samples, but if you want lossless storage you shouldn't be changing
 * colorspace anyway.
 * The Cr=>R and Cb=>B values can be rounded to integers in advance; the
 * values for the G calculation are left scaled up, since we must add them
 * together before rounding.
 */

#define SCALEBITS       16      /* speediest right-shift on some machines */
#define ONE_HALF        ((JLONG)1 << (SCALEBITS - 1))
#define FIX(x)          ((JLONG)((x) * (1L << SCALEBITS) + 0.5))

/* We allocate one big table for RGB->Y conversion and divide it up into
 * three parts, instead of doing three alloc_small requests.  This lets us
 * use a single table base address, which can be held in a register in the
 * inner loops on many machines (more than can hold all three addresses,
 * anyway).
 */

#define R_Y_OFF         0                       /* offset to R => Y section */
#define G_Y_OFF         (1 * (_MAXJSAMPLE + 1)) /* offset to G => Y section */
#define B_Y_OFF         (2 * (_MAXJSAMPLE + 1)) /* etc. */
#define TABLE_SIZE      (3 * (_MAXJSAMPLE + 1))
#define JD_COLOR_RANGE(i) range_limit[(i) + (_MAXJSAMPLE + 1)]


/* Include inline routines for colorspace extensions */

#include "jdcolext.c"
#undef RGB_RED
#undef RGB_GREEN
#undef RGB_BLUE
#undef RGB_PIXELSIZE

#define RGB_RED  EXT_RGB_RED
#define RGB_GREEN  EXT_RGB_GREEN
#define RGB_BLUE  EXT_RGB_BLUE
#define RGB_PIXELSIZE  EXT_RGB_PIXELSIZE
#define ycc_rgb_convert  ycc_extrgb_convert
#define gray_rgb_convert  gray_extrgb_convert
#define rgb_rgb_convert  rgb_extrgb_convert
#include "jdcolext.c"
#undef RGB_RED
#undef RGB_GREEN
#undef RGB_BLUE
#undef RGB_PIXELSIZE
#undef ycc_rgb_convert
#undef gray_rgb_convert
#undef rgb_rgb_convert

#define RGB_RED  EXT_RGBX_RED
#define RGB_GREEN  EXT_RGBX_GREEN
#define RGB_BLUE  EXT_RGBX_BLUE
#define RGB_ALPHA  3
#define RGB_PIXELSIZE  EXT_RGBX_PIXELSIZE
#define ycc_rgb_convert  ycc_extrgbx_convert
#define gray_rgb_convert  gray_extrgbx_convert
#define rgb_rgb_convert  rgb_extrgbx_convert
#include "jdcolext.c"
#undef RGB_RED
#undef RGB_GREEN
#undef RGB_BLUE
#undef RGB_ALPHA
#undef RGB_PIXELSIZE
#undef ycc_rgb_convert
#undef gray_rgb_convert
#undef rgb_rgb_convert

#define RGB_RED  EXT_BGR_RED
#define RGB_GREEN  EXT_BGR_GREEN
#define RGB_BLUE  EXT_BGR_BLUE
#define RGB_PIXELSIZE  EXT_BGR_PIXELSIZE
#define ycc_rgb_convert  ycc_extbgr_convert
#define gray_rgb_convert  gray_extbgr_convert
#define rgb_rgb_convert  rgb_extbgr_convert
#include "jdcolext.c"
#undef RGB_RED
#undef RGB_GREEN
#undef RGB_BLUE
#undef RGB_PIXELSIZE
#undef ycc_rgb_convert
#undef gray_rgb_convert
#undef rgb_rgb_convert

#define RGB_RED  EXT_BGRX_RED
#define RGB_GREEN  EXT_BGRX_GREEN
#define RGB_BLUE  EXT_BGRX_BLUE
#define RGB_ALPHA  3
#define RGB_PIXELSIZE  EXT_BGRX_PIXELSIZE
#define ycc_rgb_convert  ycc_extbgrx_convert
#define gray_rgb_convert  gray_extbgrx_convert
#define rgb_rgb_convert  rgb_extbgrx_convert
#include "jdcolext.c"
#undef RGB_RED
#undef RGB_GREEN
#undef RGB_BLUE
#undef RGB_ALPHA
#undef RGB_PIXELSIZE
#undef ycc_rgb_convert
#undef gray_rgb_convert
#undef rgb_rgb_convert

#define RGB_RED  EXT_XBGR_RED
#define RGB_GREEN  EXT_XBGR_GREEN
#define RGB_BLUE  EXT_XBGR_BLUE
#define RGB_ALPHA  0
#define RGB_PIXELSIZE  EXT_XBGR_PIXELSIZE
#define ycc_rgb_convert  ycc_extxbgr_convert
#define gray_rgb_convert  gray_extxbgr_convert
#define rgb_rgb_convert  rgb_extxbgr_convert
#include "jdcolext.c"
#undef RGB_RED
#undef RGB_GREEN
#undef RGB_BLUE
#undef RGB_ALPHA
#undef RGB_PIXELSIZE
#undef ycc_rgb_convert
#undef gray_rgb_convert
#undef rgb_rgb_convert

#define RGB_RED  EXT_XRGB_RED
#define RGB_GREEN  EXT_XRGB_GREEN
#define RGB_BLUE  EXT_XRGB_BLUE
#define RGB_ALPHA  0
#define RGB_PIXELSIZE  EXT_XRGB_PIXELSIZE
#define ycc_rgb_convert  ycc_extxrgb_convert
#define gray_rgb_convert  gray_extxrgb_convert
#define rgb_rgb_convert  rgb_extxrgb_convert
#include "jdcolext.c"
#undef RGB_RED
#undef RGB_GREEN
#undef RGB_BLUE
#undef RGB_ALPHA
#undef RGB_PIXELSIZE
#undef ycc_rgb_convert
#undef gray_rgb_convert
#undef rgb_rgb_convert


/*
 * Initialize tables for YCC->RGB colorspace conversion.
 */

LOCAL(void)
build_ycc_rgb_table(j_decompress_ptr cinfo)
{
#if BITS_IN_JSAMPLE != 16
  my_cconvert_ptr cconvert = jdcolor_cconvert(cinfo);
  int i;
  JLONG x;
  int *Cr_r_tab, *Cb_b_tab;
  JLONG *Cr_g_tab, *Cb_g_tab;
  jdcolor_int_view Cr_r_view, Cb_b_view;
  jdcolor_long_view Cr_g_view, Cb_g_view;
  SHIFT_TEMPS

  Cr_r_tab = jdcolor_int_from_void
    (jdcolor_alloc(cinfo, (_MAXJSAMPLE + 1) * sizeof(int)));
  Cb_b_tab = jdcolor_int_from_void
    (jdcolor_alloc(cinfo, (_MAXJSAMPLE + 1) * sizeof(int)));
  Cr_g_tab = jdcolor_long_from_void
    (jdcolor_alloc(cinfo, (_MAXJSAMPLE + 1) * sizeof(JLONG)));
  Cb_g_tab = jdcolor_long_from_void
    (jdcolor_alloc(cinfo, (_MAXJSAMPLE + 1) * sizeof(JLONG)));
  cconvert->Cr_r_tab = Cr_r_tab;
  cconvert->Cb_b_tab = Cb_b_tab;
  cconvert->Cr_g_tab = Cr_g_tab;
  cconvert->Cb_g_tab = Cb_g_tab;
  J_UNSAFE_BEGIN
  Cr_r_view = J_FORGE_BIDI(int *, Cr_r_tab, _MAXJSAMPLE + 1);
  Cb_b_view = J_FORGE_BIDI(int *, Cb_b_tab, _MAXJSAMPLE + 1);
  Cr_g_view = J_FORGE_BIDI(JLONG *, Cr_g_tab, _MAXJSAMPLE + 1);
  Cb_g_view = J_FORGE_BIDI(JLONG *, Cb_g_tab, _MAXJSAMPLE + 1);
  J_UNSAFE_END;

  for (i = 0, x = -_CENTERJSAMPLE; i <= _MAXJSAMPLE; i++, x++) {
    /* i is the actual input pixel value, in the range 0.._MAXJSAMPLE */
    /* The Cb or Cr value we are thinking of is x = i - _CENTERJSAMPLE */
    /* Cr=>R value is nearest int to 1.40200 * x */
    Cr_r_view[i] = (int)
                    RIGHT_SHIFT(FIX(1.40200) * x + ONE_HALF, SCALEBITS);
    /* Cb=>B value is nearest int to 1.77200 * x */
    Cb_b_view[i] = (int)
                    RIGHT_SHIFT(FIX(1.77200) * x + ONE_HALF, SCALEBITS);
    /* Cr=>G value is scaled-up -0.71414 * x */
    Cr_g_view[i] = (-FIX(0.71414)) * x;
    /* Cb=>G value is scaled-up -0.34414 * x */
    /* We also add in ONE_HALF so that need not do it in inner loop */
    Cb_g_view[i] = (-FIX(0.34414)) * x + ONE_HALF;
  }
#else
  ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
#endif
}


/**************** Cases other than YCbCr -> RGB **************/


/*
 * Initialize for RGB->grayscale colorspace conversion.
 */

LOCAL(void)
build_rgb_y_table(j_decompress_ptr cinfo)
{
#if BITS_IN_JSAMPLE != 16
  my_cconvert_ptr cconvert = jdcolor_cconvert(cinfo);
  JLONG *rgb_y_tab;
  jdcolor_long_view table;
  JLONG i;

  /* Allocate and fill in the conversion tables. */
  rgb_y_tab = jdcolor_long_from_void
    (jdcolor_alloc(cinfo, TABLE_SIZE * sizeof(JLONG)));
  cconvert->rgb_y_tab = rgb_y_tab;
  J_UNSAFE_BEGIN
  table = J_FORGE_BIDI(JLONG *, rgb_y_tab, TABLE_SIZE);
  J_UNSAFE_END;

  for (i = 0; i <= _MAXJSAMPLE; i++) {
    table[i + R_Y_OFF] = FIX(0.29900) * i;
    table[i + G_Y_OFF] = FIX(0.58700) * i;
    table[i + B_Y_OFF] = FIX(0.11400) * i + ONE_HALF;
  }
#else
  ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
#endif
}


/*
 * Convert RGB to grayscale.
 */

METHODDEF(void)
rgb_gray_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                 JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
#if BITS_IN_JSAMPLE != 16
  my_cconvert_ptr cconvert = jdcolor_cconvert(cinfo);
  register int r, g, b;
  jdcolor_long_view ctab;
  jdcolor_planes_view input_planes;
  jdcolor_rows_view input_rows0, input_rows1, input_rows2, output_rows;
  jdcolor_samples_view inrow0, inrow1, inrow2, outrow;
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
  int row;

  if (num_rows <= 0)
    return;
  J_UNSAFE_BEGIN
  input_planes = J_FORGE_BIDI(_JSAMPARRAY *, input_buf, 3);
  input_rows0 = J_FORGE_BIDI(_JSAMPROW *, input_planes[0],
                             input_row + (JDIMENSION)num_rows);
  input_rows1 = J_FORGE_BIDI(_JSAMPROW *, input_planes[1],
                             input_row + (JDIMENSION)num_rows);
  input_rows2 = J_FORGE_BIDI(_JSAMPROW *, input_planes[2],
                             input_row + (JDIMENSION)num_rows);
  output_rows = J_FORGE_BIDI(_JSAMPROW *, output_buf, (JDIMENSION)num_rows);
  ctab = J_FORGE_BIDI(JLONG *, cconvert->rgb_y_tab, TABLE_SIZE);
  J_UNSAFE_END;
  for (row = 0; row < num_rows; row++) {
    JDIMENSION src_row = input_row + (JDIMENSION)row;
    J_UNSAFE_BEGIN
    inrow0 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[src_row], num_cols);
    inrow1 = J_FORGE_BIDI(_JSAMPLE *, input_rows1[src_row], num_cols);
    inrow2 = J_FORGE_BIDI(_JSAMPLE *, input_rows2[src_row], num_cols);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[row], num_cols);
    J_UNSAFE_END;
    for (col = 0; col < num_cols; col++) {
      r = inrow0[col];
      g = inrow1[col];
      b = inrow2[col];
      /* Y */
      outrow[col] = (_JSAMPLE)((ctab[r + R_Y_OFF] + ctab[g + G_Y_OFF] +
                                ctab[b + B_Y_OFF]) >> SCALEBITS);
    }
  }
#else
  ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
#endif
}


/*
 * Color conversion for no colorspace change: just copy the data,
 * converting from separate-planes to interleaved representation.
 */

METHODDEF(void)
null_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
             JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
  jdcolor_planes_view input_planes;
  jdcolor_rows_view input_rows, output_rows;
  jdcolor_samples_view inrow, outrow;
  register JDIMENSION col;
  register int num_components = cinfo->num_components;
  JDIMENSION num_cols = cinfo->output_width;
  int ci;
  int row;

  if (num_rows <= 0)
    return;
  J_UNSAFE_BEGIN
  input_planes = J_FORGE_BIDI(_JSAMPARRAY *, input_buf,
                              (JDIMENSION)num_components);
  output_rows = J_FORGE_BIDI(_JSAMPROW *, output_buf, (JDIMENSION)num_rows);
  J_UNSAFE_END;
  for (row = 0; row < num_rows; row++) {
    JDIMENSION src_row = input_row + (JDIMENSION)row;
    J_UNSAFE_BEGIN
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[row],
                          num_cols * (JDIMENSION)num_components);
    J_UNSAFE_END;
    for (ci = 0; ci < num_components; ci++) {
      J_UNSAFE_BEGIN
      input_rows = J_FORGE_BIDI(_JSAMPROW *, input_planes[ci], src_row + 1);
      inrow = J_FORGE_BIDI(_JSAMPLE *, input_rows[src_row], num_cols);
      J_UNSAFE_END;
      for (col = 0; col < num_cols; col++)
        outrow[col * (JDIMENSION)num_components + (JDIMENSION)ci] = inrow[col];
    }
  }
}


/*
 * Color conversion for grayscale: just copy the data.
 * This also works for YCbCr -> grayscale conversion, in which
 * we just copy the Y (luminance) component and ignore chrominance.
 */

METHODDEF(void)
grayscale_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                  JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
  jdcolor_planes_view input_planes;
  jdcolor_rows_view input_rows, output_rows;
  jdcolor_samples_view inrow, outrow;
  JDIMENSION num_cols = cinfo->output_width;
  JDIMENSION col;
  int row;

  if (num_rows <= 0)
    return;
  J_UNSAFE_BEGIN
  input_planes = J_FORGE_BIDI(_JSAMPARRAY *, input_buf, 1);
  input_rows = J_FORGE_BIDI(_JSAMPROW *, input_planes[0],
                            input_row + (JDIMENSION)num_rows);
  output_rows = J_FORGE_BIDI(_JSAMPROW *, output_buf, (JDIMENSION)num_rows);
  J_UNSAFE_END;
  for (row = 0; row < num_rows; row++) {
    JDIMENSION src_row = input_row + (JDIMENSION)row;
    J_UNSAFE_BEGIN
    inrow = J_FORGE_BIDI(_JSAMPLE *, input_rows[src_row], num_cols);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[row], num_cols);
    J_UNSAFE_END;
    for (col = 0; col < num_cols; col++)
      outrow[col] = inrow[col];
  }
}


/*
 * Adobe-style YCCK->CMYK conversion.
 * We convert YCbCr to R=1-C, G=1-M, and B=1-Y using the same
 * conversion as above, while passing K (black) unchanged.
 * We assume build_ycc_rgb_table has been called.
 */

METHODDEF(void)
ycck_cmyk_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                  JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
#if BITS_IN_JSAMPLE != 16
  my_cconvert_ptr cconvert = jdcolor_cconvert(cinfo);
  register int y, cb, cr;
  jdcolor_planes_view input_planes;
  jdcolor_rows_view input_rows0, input_rows1, input_rows2, input_rows3;
  jdcolor_rows_view output_rows;
  jdcolor_samples_view inrow0, inrow1, inrow2, inrow3, outrow;
  jdcolor_samples_view range_limit;
  jdcolor_int_view Crrtab, Cbbtab;
  jdcolor_long_view Crgtab, Cbgtab;
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
  int row;
  SHIFT_TEMPS

  if (num_rows <= 0)
    return;
  J_UNSAFE_BEGIN
  input_planes = J_FORGE_BIDI(_JSAMPARRAY *, input_buf, 4);
  input_rows0 = J_FORGE_BIDI(_JSAMPROW *, input_planes[0],
                             input_row + (JDIMENSION)num_rows);
  input_rows1 = J_FORGE_BIDI(_JSAMPROW *, input_planes[1],
                             input_row + (JDIMENSION)num_rows);
  input_rows2 = J_FORGE_BIDI(_JSAMPROW *, input_planes[2],
                             input_row + (JDIMENSION)num_rows);
  input_rows3 = J_FORGE_BIDI(_JSAMPROW *, input_planes[3],
                             input_row + (JDIMENSION)num_rows);
  output_rows = J_FORGE_BIDI(_JSAMPROW *, output_buf, (JDIMENSION)num_rows);
  range_limit = J_FORGE_BIDI(_JSAMPLE *, jdcolext_range_base(cinfo),
                             5 * (_MAXJSAMPLE + 1) + _CENTERJSAMPLE);
  Crrtab = J_FORGE_BIDI(int *, cconvert->Cr_r_tab, _MAXJSAMPLE + 1);
  Cbbtab = J_FORGE_BIDI(int *, cconvert->Cb_b_tab, _MAXJSAMPLE + 1);
  Crgtab = J_FORGE_BIDI(JLONG *, cconvert->Cr_g_tab, _MAXJSAMPLE + 1);
  Cbgtab = J_FORGE_BIDI(JLONG *, cconvert->Cb_g_tab, _MAXJSAMPLE + 1);
  J_UNSAFE_END;
  for (row = 0; row < num_rows; row++) {
    JDIMENSION src_row = input_row + (JDIMENSION)row;
    J_UNSAFE_BEGIN
    inrow0 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[src_row], num_cols);
    inrow1 = J_FORGE_BIDI(_JSAMPLE *, input_rows1[src_row], num_cols);
    inrow2 = J_FORGE_BIDI(_JSAMPLE *, input_rows2[src_row], num_cols);
    inrow3 = J_FORGE_BIDI(_JSAMPLE *, input_rows3[src_row], num_cols);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[row], num_cols * 4);
    J_UNSAFE_END;
    for (col = 0; col < num_cols; col++) {
      y  = inrow0[col];
      cb = inrow1[col];
      cr = inrow2[col];
      /* Range-limiting is essential due to noise introduced by DCT losses. */
      outrow[col * 4] = JD_COLOR_RANGE(_MAXJSAMPLE - (y + Crrtab[cr]));
      outrow[col * 4 + 1] = JD_COLOR_RANGE(_MAXJSAMPLE - (y +  /* green */
                              ((int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr],
                                                 SCALEBITS))));
      outrow[col * 4 + 2] = JD_COLOR_RANGE(_MAXJSAMPLE - (y + Cbbtab[cb]));
      /* K passes through unchanged */
      outrow[col * 4 + 3] = inrow3[col];
    }
  }
#else
  ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
#endif
}


/*
 * RGB565 conversion
 */

#define PACK_SHORT_565_LE(r, g, b) \
  ((((r) << 8) & 0xF800) | (((g) << 3) & 0x7E0) | ((b) >> 3))
#define PACK_SHORT_565_BE(r, g, b) \
  (((r) & 0xF8) | ((g) >> 5) | (((g) << 11) & 0xE000) | (((b) << 5) & 0x1F00))

#define PACK_TWO_PIXELS_LE(l, r)    ((r << 16) | l)
#define PACK_TWO_PIXELS_BE(l, r)    ((l << 16) | r)

#define PACK_NEED_ALIGNMENT(ptr)    (((size_t)(ptr)) & 3)

#define WRITE_TWO_ALIGNED_PIXELS(addr, pixels)  ((*(int *)(addr)) = pixels)

#define DITHER_565_R(r, dither)  ((r) + ((dither) & 0xFF))
#define DITHER_565_G(g, dither)  ((g) + (((dither) & 0xFF) >> 1))
#define DITHER_565_B(b, dither)  ((b) + ((dither) & 0xFF))


/* Declarations for ordered dithering
 *
 * We use a 4x4 ordered dither array packed into 32 bits.  This array is
 * sufficient for dithering RGB888 to RGB565.
 */

#define DITHER_MASK       0x3
#define DITHER_ROTATE(x)  ((((x) & 0xFF) << 24) | (((x) >> 8) & 0x00FFFFFF))
static const JLONG dither_matrix[4] = {
  0x0008020A,
  0x0C040E06,
  0x030B0109,
  0x0F070D05
};

/* RGB565 rows are byte-packed and may be unaligned.  The caller supplies
 * the two (or four) bytes reserved for each pixel; memcpy avoids both the
 * alignment assumption and a typed pointer cast. */
J_UNSAFE static INLINE void
jdcolor_write_565(_JSAMPLE *p, JLONG pixels)
{
  INT16 value = (INT16)pixels;
  jdcolor_bytes_view view;
  view = J_FORGE_BYTES(void *, (void *)p, sizeof(value));
  memcpy(view, &value, sizeof(value));
}

J_UNSAFE static INLINE void
jdcolor_write_565_pair(_JSAMPLE *p, JLONG pixels)
{
  int value = (int)pixels;
  jdcolor_bytes_view view;
  view = J_FORGE_BYTES(void *, (void *)p, sizeof(value));
  memcpy(view, &value, sizeof(value));
}

/* Only the address alignment is inspected; no output memory is accessed. */
J_UNSAFE static INLINE boolean
jdcolor_565_unaligned(_JSAMPLE *p)
{
  return PACK_NEED_ALIGNMENT(p) != 0;
}


static INLINE boolean is_big_endian(void)
{
  int test_value = 1;
  if (*(char *)&test_value != 1)
    return TRUE;
  return FALSE;
}


/* Include inline routines for RGB565 conversion */

#define PACK_SHORT_565  PACK_SHORT_565_LE
#define PACK_TWO_PIXELS  PACK_TWO_PIXELS_LE
#define ycc_rgb565_convert_internal  ycc_rgb565_convert_le
#define ycc_rgb565D_convert_internal  ycc_rgb565D_convert_le
#define rgb_rgb565_convert_internal  rgb_rgb565_convert_le
#define rgb_rgb565D_convert_internal  rgb_rgb565D_convert_le
#define gray_rgb565_convert_internal  gray_rgb565_convert_le
#define gray_rgb565D_convert_internal  gray_rgb565D_convert_le
#include "jdcol565.c"
#undef PACK_SHORT_565
#undef PACK_TWO_PIXELS
#undef ycc_rgb565_convert_internal
#undef ycc_rgb565D_convert_internal
#undef rgb_rgb565_convert_internal
#undef rgb_rgb565D_convert_internal
#undef gray_rgb565_convert_internal
#undef gray_rgb565D_convert_internal

#define PACK_SHORT_565  PACK_SHORT_565_BE
#define PACK_TWO_PIXELS  PACK_TWO_PIXELS_BE
#define ycc_rgb565_convert_internal  ycc_rgb565_convert_be
#define ycc_rgb565D_convert_internal  ycc_rgb565D_convert_be
#define rgb_rgb565_convert_internal  rgb_rgb565_convert_be
#define rgb_rgb565D_convert_internal  rgb_rgb565D_convert_be
#define gray_rgb565_convert_internal  gray_rgb565_convert_be
#define gray_rgb565D_convert_internal  gray_rgb565D_convert_be
#include "jdcol565.c"
#undef PACK_SHORT_565
#undef PACK_TWO_PIXELS
#undef ycc_rgb565_convert_internal
#undef ycc_rgb565D_convert_internal
#undef rgb_rgb565_convert_internal
#undef rgb_rgb565D_convert_internal
#undef gray_rgb565_convert_internal
#undef gray_rgb565D_convert_internal


METHODDEF(void)
ycc_rgb565_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                   JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
  if (is_big_endian())
    ycc_rgb565_convert_be(cinfo, input_buf, input_row, output_buf, num_rows);
  else
    ycc_rgb565_convert_le(cinfo, input_buf, input_row, output_buf, num_rows);
}


METHODDEF(void)
ycc_rgb565D_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                    JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
  if (is_big_endian())
    ycc_rgb565D_convert_be(cinfo, input_buf, input_row, output_buf, num_rows);
  else
    ycc_rgb565D_convert_le(cinfo, input_buf, input_row, output_buf, num_rows);
}


METHODDEF(void)
rgb_rgb565_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                   JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
  if (is_big_endian())
    rgb_rgb565_convert_be(cinfo, input_buf, input_row, output_buf, num_rows);
  else
    rgb_rgb565_convert_le(cinfo, input_buf, input_row, output_buf, num_rows);
}


METHODDEF(void)
rgb_rgb565D_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                    JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
  if (is_big_endian())
    rgb_rgb565D_convert_be(cinfo, input_buf, input_row, output_buf, num_rows);
  else
    rgb_rgb565D_convert_le(cinfo, input_buf, input_row, output_buf, num_rows);
}


METHODDEF(void)
gray_rgb565_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                    JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
  if (is_big_endian())
    gray_rgb565_convert_be(cinfo, input_buf, input_row, output_buf, num_rows);
  else
    gray_rgb565_convert_le(cinfo, input_buf, input_row, output_buf, num_rows);
}


METHODDEF(void)
gray_rgb565D_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                     JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
  if (is_big_endian())
    gray_rgb565D_convert_be(cinfo, input_buf, input_row, output_buf, num_rows);
  else
    gray_rgb565D_convert_le(cinfo, input_buf, input_row, output_buf, num_rows);
}


/*
 * Empty method for start_pass.
 */

METHODDEF(void)
start_pass_dcolor(j_decompress_ptr cinfo)
{
  /* no work needed */
}


/*
 * Module initialization routine for output colorspace conversion.
 */

GLOBAL(void)
_jinit_color_deconverter(j_decompress_ptr cinfo)
{
  my_cconvert_ptr cconvert;
  jdcolor_component_view components;
  int ci;

#ifdef D_LOSSLESS_SUPPORTED
  if (cinfo->master->lossless) {
#if BITS_IN_JSAMPLE == 8
    if (cinfo->data_precision > BITS_IN_JSAMPLE || cinfo->data_precision < 2)
#else
    if (cinfo->data_precision > BITS_IN_JSAMPLE ||
        cinfo->data_precision < BITS_IN_JSAMPLE - 3)
#endif
      ERREXIT1(cinfo, JERR_BAD_PRECISION, cinfo->data_precision);
  } else
#endif
  {
    if (cinfo->data_precision != BITS_IN_JSAMPLE)
      ERREXIT1(cinfo, JERR_BAD_PRECISION, cinfo->data_precision);
  }

  cconvert = jdcolor_converter_from_void
    (jdcolor_alloc(cinfo, sizeof(my_color_deconverter)));
  cinfo->cconvert = jdcolor_pub(cconvert);
  cconvert->pub.start_pass = start_pass_dcolor;

  /* Make sure num_components agrees with jpeg_color_space */
  switch (cinfo->jpeg_color_space) {
  case JCS_GRAYSCALE:
    if (cinfo->num_components != 1)
      ERREXIT(cinfo, JERR_BAD_J_COLORSPACE);
    break;

  case JCS_RGB:
  case JCS_YCbCr:
    if (cinfo->num_components != 3)
      ERREXIT(cinfo, JERR_BAD_J_COLORSPACE);
    break;

  case JCS_CMYK:
  case JCS_YCCK:
    if (cinfo->num_components != 4)
      ERREXIT(cinfo, JERR_BAD_J_COLORSPACE);
    break;

  default:                      /* JCS_UNKNOWN can be anything */
    if (cinfo->num_components < 1)
      ERREXIT(cinfo, JERR_BAD_J_COLORSPACE);
    break;
  }

  /* Set out_color_components and conversion method based on requested space.
   * Also clear the component_needed flags for any unused components,
   * so that earlier pipeline stages can avoid useless computation.
   * NOTE: We do not allow any lossy color conversion algorithms in lossless
   * mode.
   */

  switch (cinfo->out_color_space) {
  case JCS_GRAYSCALE:
#ifdef D_LOSSLESS_SUPPORTED
    if (cinfo->master->lossless &&
        cinfo->jpeg_color_space != cinfo->out_color_space)
      ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
#endif
    cinfo->out_color_components = 1;
    if (cinfo->jpeg_color_space == JCS_GRAYSCALE ||
        cinfo->jpeg_color_space == JCS_YCbCr) {
      cconvert->pub._color_convert = grayscale_convert;
      /* For color->grayscale conversion, only the Y (0) component is needed */
      if (cinfo->comp_info == NULL)
        J_SAFE_ABORT();
      J_UNSAFE_BEGIN
      components = J_FORGE_BIDI(jpeg_component_info *, cinfo->comp_info,
                                (JDIMENSION)cinfo->num_components);
      J_UNSAFE_END;
      for (ci = 1; ci < cinfo->num_components; ci++)
        components[ci].component_needed = FALSE;
    } else if (cinfo->jpeg_color_space == JCS_RGB) {
      cconvert->pub._color_convert = rgb_gray_convert;
      build_rgb_y_table(cinfo);
    } else
      ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
    break;

  case JCS_RGB:
  case JCS_EXT_RGB:
  case JCS_EXT_RGBX:
  case JCS_EXT_BGR:
  case JCS_EXT_BGRX:
  case JCS_EXT_XBGR:
  case JCS_EXT_XRGB:
  case JCS_EXT_RGBA:
  case JCS_EXT_BGRA:
  case JCS_EXT_ABGR:
  case JCS_EXT_ARGB:
#ifdef D_LOSSLESS_SUPPORTED
    if (cinfo->master->lossless && cinfo->jpeg_color_space != JCS_RGB)
      ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
#endif
    cinfo->out_color_components = rgb_pixelsize[cinfo->out_color_space];
    if (cinfo->jpeg_color_space == JCS_YCbCr) {
#if J_SIMD_ENABLED
      if (jsimd_set_ycc_rgb(cinfo))
        cconvert->pub._color_convert = jsimd_color_deconvert;
      else
#endif
      {
        switch (cinfo->out_color_space) {
        case JCS_EXT_RGB:
          cconvert->pub._color_convert = ycc_extrgb_convert;
          break;
        case JCS_EXT_RGBX:
        case JCS_EXT_RGBA:
          cconvert->pub._color_convert = ycc_extrgbx_convert;
          break;
        case JCS_EXT_BGR:
          cconvert->pub._color_convert = ycc_extbgr_convert;
          break;
        case JCS_EXT_BGRX:
        case JCS_EXT_BGRA:
          cconvert->pub._color_convert = ycc_extbgrx_convert;
          break;
        case JCS_EXT_XBGR:
        case JCS_EXT_ABGR:
          cconvert->pub._color_convert = ycc_extxbgr_convert;
          break;
        case JCS_EXT_XRGB:
        case JCS_EXT_ARGB:
          cconvert->pub._color_convert = ycc_extxrgb_convert;
          break;
        default:
          cconvert->pub._color_convert = ycc_rgb_convert;
        }
        build_ycc_rgb_table(cinfo);
      }
    } else if (cinfo->jpeg_color_space == JCS_GRAYSCALE) {
      switch (cinfo->out_color_space) {
      case JCS_EXT_RGB:
        cconvert->pub._color_convert = gray_extrgb_convert;
        break;
      case JCS_EXT_RGBX:
      case JCS_EXT_RGBA:
        cconvert->pub._color_convert = gray_extrgbx_convert;
        break;
      case JCS_EXT_BGR:
        cconvert->pub._color_convert = gray_extbgr_convert;
        break;
      case JCS_EXT_BGRX:
      case JCS_EXT_BGRA:
        cconvert->pub._color_convert = gray_extbgrx_convert;
        break;
      case JCS_EXT_XBGR:
      case JCS_EXT_ABGR:
        cconvert->pub._color_convert = gray_extxbgr_convert;
        break;
      case JCS_EXT_XRGB:
      case JCS_EXT_ARGB:
        cconvert->pub._color_convert = gray_extxrgb_convert;
        break;
      default:
        cconvert->pub._color_convert = gray_rgb_convert;
      }
    } else if (cinfo->jpeg_color_space == JCS_RGB) {
      if (rgb_red[cinfo->out_color_space] == 0 &&
          rgb_green[cinfo->out_color_space] == 1 &&
          rgb_blue[cinfo->out_color_space] == 2 &&
          rgb_pixelsize[cinfo->out_color_space] == 3)
        cconvert->pub._color_convert = null_convert;
      else {
        switch (cinfo->out_color_space) {
        case JCS_EXT_RGB:
          cconvert->pub._color_convert = rgb_extrgb_convert;
          break;
        case JCS_EXT_RGBX:
        case JCS_EXT_RGBA:
          cconvert->pub._color_convert = rgb_extrgbx_convert;
          break;
        case JCS_EXT_BGR:
          cconvert->pub._color_convert = rgb_extbgr_convert;
          break;
        case JCS_EXT_BGRX:
        case JCS_EXT_BGRA:
          cconvert->pub._color_convert = rgb_extbgrx_convert;
          break;
        case JCS_EXT_XBGR:
        case JCS_EXT_ABGR:
          cconvert->pub._color_convert = rgb_extxbgr_convert;
          break;
        case JCS_EXT_XRGB:
        case JCS_EXT_ARGB:
          cconvert->pub._color_convert = rgb_extxrgb_convert;
          break;
        default:
          cconvert->pub._color_convert = rgb_rgb_convert;
        }
      }
    } else
      ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
    break;

  case JCS_RGB565:
#ifdef D_LOSSLESS_SUPPORTED
    if (cinfo->master->lossless)
      ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
#endif
    cinfo->out_color_components = 3;
    if (cinfo->dither_mode == JDITHER_NONE) {
      if (cinfo->jpeg_color_space == JCS_YCbCr) {
#if J_SIMD_ENABLED
        if (jsimd_set_ycc_rgb565(cinfo))
          cconvert->pub._color_convert = jsimd_color_deconvert;
        else
#endif
        {
          cconvert->pub._color_convert = ycc_rgb565_convert;
          build_ycc_rgb_table(cinfo);
        }
      } else if (cinfo->jpeg_color_space == JCS_GRAYSCALE) {
        cconvert->pub._color_convert = gray_rgb565_convert;
      } else if (cinfo->jpeg_color_space == JCS_RGB) {
        cconvert->pub._color_convert = rgb_rgb565_convert;
      } else
        ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
    } else {
      /* only ordered dithering is supported */
      if (cinfo->jpeg_color_space == JCS_YCbCr) {
        cconvert->pub._color_convert = ycc_rgb565D_convert;
        build_ycc_rgb_table(cinfo);
      } else if (cinfo->jpeg_color_space == JCS_GRAYSCALE) {
        cconvert->pub._color_convert = gray_rgb565D_convert;
      } else if (cinfo->jpeg_color_space == JCS_RGB) {
        cconvert->pub._color_convert = rgb_rgb565D_convert;
      } else
        ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
    }
    break;

  case JCS_CMYK:
#ifdef D_LOSSLESS_SUPPORTED
    if (cinfo->master->lossless &&
        cinfo->jpeg_color_space != cinfo->out_color_space)
      ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
#endif
    cinfo->out_color_components = 4;
    if (cinfo->jpeg_color_space == JCS_YCCK) {
      cconvert->pub._color_convert = ycck_cmyk_convert;
      build_ycc_rgb_table(cinfo);
    } else if (cinfo->jpeg_color_space == JCS_CMYK) {
      cconvert->pub._color_convert = null_convert;
    } else
      ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
    break;

  default:
    /* Permit null conversion to same output space */
    if (cinfo->out_color_space == cinfo->jpeg_color_space) {
      cinfo->out_color_components = cinfo->num_components;
      cconvert->pub._color_convert = null_convert;
    } else                      /* unsupported non-null conversion */
      ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
    break;
  }

  if (cinfo->quantize_colors)
    cinfo->output_components = 1; /* single colormapped output component */
  else
    cinfo->output_components = cinfo->out_color_components;
}

#endif /* BITS_IN_JSAMPLE != 16 || defined(D_LOSSLESS_SUPPORTED) */
