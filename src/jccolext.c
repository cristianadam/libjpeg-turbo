/*
 * jccolext.c
 *
 * This file was part of the Independent JPEG Group's software:
 * Copyright (C) 1991-1996, Thomas G. Lane.
 * libjpeg-turbo Modifications:
 * Copyright (C) 2009-2012, 2015, 2022, 2025, D. R. Commander.
 * For conditions of distribution and use, see the accompanying README.ijg
 * file.
 *
 * This file contains input colorspace conversion routines.
 */


/* This file is included by jccolor.c */


#ifdef __SAFE_C__
#define JCCOLEX_BIDI __bidi_indexable
#else
#define JCCOLEX_BIDI
#endif

/* The public converter pointer is an opaque pointer to this private
 * subobject.  The cast is confined to this helper; the conversion routines
 * below only follow views forged from the resulting private state. */
#ifndef JCCOLEX_CCONVERT_HELPER
#define JCCOLEX_CCONVERT_HELPER
J_UNSAFE static INLINE my_cconvert_ptr
jccolext_cconvert(j_compress_ptr cinfo)
{
  return (my_cconvert_ptr)cinfo->cconvert;
}
#endif


/*
 * Convert some rows of samples to the JPEG colorspace.
 *
 * Note that we change from the application's interleaved-pixel format
 * to our internal noninterleaved, one-plane-per-component format.
 * The input buffer is therefore three times as wide as the output buffer.
 *
 * A starting row offset is provided only for the output buffer.  The caller
 * can easily adjust the passed input_buf value to accommodate any row
 * offset required on that side.
 */

INLINE
LOCAL(void)
rgb_ycc_convert(j_compress_ptr cinfo, _JSAMPARRAY input_buf,
                _JSAMPIMAGE output_buf, JDIMENSION output_row, int num_rows)
{
#if BITS_IN_JSAMPLE != 16
  my_cconvert_ptr cconvert = jccolext_cconvert(cinfo);
  register int r, g, b;
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->image_width;
  JDIMENSION input_row = 0;
  _JSAMPROW * JCCOLEX_BIDI input_rows;
  _JSAMPARRAY * JCCOLEX_BIDI output_planes;
  _JSAMPROW * JCCOLEX_BIDI output_rows0;
  _JSAMPROW * JCCOLEX_BIDI output_rows1;
  _JSAMPROW * JCCOLEX_BIDI output_rows2;
  _JSAMPLE * JCCOLEX_BIDI inrow;
  _JSAMPLE * JCCOLEX_BIDI outrow0;
  _JSAMPLE * JCCOLEX_BIDI outrow1;
  _JSAMPLE * JCCOLEX_BIDI outrow2;
  JLONG * JCCOLEX_BIDI ctab;

  if (num_rows <= 0)
    return;

  /* The caller supplies num_rows input rows, three output planes, and the
   * TABLE_SIZE-entry conversion table allocated by jccolor.c. */
  J_UNSAFE_BEGIN
  input_rows = J_FORGE_BIDI(_JSAMPROW *, input_buf, (JDIMENSION)num_rows);
  output_planes = J_FORGE_BIDI(_JSAMPARRAY *, output_buf, 3);
  ctab = J_FORGE_BIDI(JLONG *, cconvert->rgb_ycc_tab, TABLE_SIZE);
  J_UNSAFE_END;

  while (--num_rows >= 0) {
    /* Each input row contains num_cols interleaved pixels; each output
     * plane row contains num_cols samples. */
    J_UNSAFE_BEGIN
    inrow = J_FORGE_BIDI(_JSAMPLE *, input_rows[input_row],
                         num_cols * RGB_PIXELSIZE);
    output_rows0 = J_FORGE_BIDI(_JSAMPROW *, output_planes[0],
                                output_row + 1);
    output_rows1 = J_FORGE_BIDI(_JSAMPROW *, output_planes[1],
                                output_row + 1);
    output_rows2 = J_FORGE_BIDI(_JSAMPROW *, output_planes[2],
                                output_row + 1);
    outrow0 = J_FORGE_BIDI(_JSAMPLE *, output_rows0[output_row], num_cols);
    outrow1 = J_FORGE_BIDI(_JSAMPLE *, output_rows1[output_row], num_cols);
    outrow2 = J_FORGE_BIDI(_JSAMPLE *, output_rows2[output_row], num_cols);
    J_UNSAFE_END;
    input_row++;
    output_row++;
    for (col = 0; col < num_cols; col++) {
      r = RANGE_LIMIT(inrow[col * RGB_PIXELSIZE + RGB_RED]);
      g = RANGE_LIMIT(inrow[col * RGB_PIXELSIZE + RGB_GREEN]);
      b = RANGE_LIMIT(inrow[col * RGB_PIXELSIZE + RGB_BLUE]);
      /* If the inputs are 0.._MAXJSAMPLE, the outputs of these equations
       * must be too; we do not need an explicit range-limiting operation.
       * Hence the value being shifted is never negative, and we don't
       * need the general RIGHT_SHIFT macro.
       */
      /* Y */
      outrow0[col] = (_JSAMPLE)((ctab[r + R_Y_OFF] + ctab[g + G_Y_OFF] +
                                 ctab[b + B_Y_OFF]) >> SCALEBITS);
      /* Cb */
      outrow1[col] = (_JSAMPLE)((ctab[r + R_CB_OFF] + ctab[g + G_CB_OFF] +
                                 ctab[b + B_CB_OFF]) >> SCALEBITS);
      /* Cr */
      outrow2[col] = (_JSAMPLE)((ctab[r + R_CR_OFF] + ctab[g + G_CR_OFF] +
                                 ctab[b + B_CR_OFF]) >> SCALEBITS);
    }
  }
#else
  ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
#endif
}


/**************** Cases other than RGB -> YCbCr **************/


/*
 * Convert some rows of samples to the JPEG colorspace.
 * This version handles RGB->grayscale conversion, which is the same
 * as the RGB->Y portion of RGB->YCbCr.
 * We assume rgb_ycc_start has been called (we only use the Y tables).
 */

INLINE
LOCAL(void)
rgb_gray_convert(j_compress_ptr cinfo, _JSAMPARRAY input_buf,
                 _JSAMPIMAGE output_buf, JDIMENSION output_row, int num_rows)
{
#if BITS_IN_JSAMPLE != 16
  my_cconvert_ptr cconvert = jccolext_cconvert(cinfo);
  register int r, g, b;
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->image_width;
  JDIMENSION input_row = 0;
  _JSAMPROW * JCCOLEX_BIDI input_rows;
  _JSAMPARRAY * JCCOLEX_BIDI output_planes;
  _JSAMPROW * JCCOLEX_BIDI output_rows;
  _JSAMPLE * JCCOLEX_BIDI inrow;
  _JSAMPLE * JCCOLEX_BIDI outrow;
  JLONG * JCCOLEX_BIDI ctab;

  if (num_rows <= 0)
    return;

  J_UNSAFE_BEGIN
  input_rows = J_FORGE_BIDI(_JSAMPROW *, input_buf, (JDIMENSION)num_rows);
  output_planes = J_FORGE_BIDI(_JSAMPARRAY *, output_buf, 1);
  ctab = J_FORGE_BIDI(JLONG *, cconvert->rgb_ycc_tab, TABLE_SIZE);
  J_UNSAFE_END;

  while (--num_rows >= 0) {
    J_UNSAFE_BEGIN
    inrow = J_FORGE_BIDI(_JSAMPLE *, input_rows[input_row],
                         num_cols * RGB_PIXELSIZE);
    output_rows = J_FORGE_BIDI(_JSAMPROW *, output_planes[0], output_row + 1);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[output_row], num_cols);
    J_UNSAFE_END;
    input_row++;
    output_row++;
    for (col = 0; col < num_cols; col++) {
      r = RANGE_LIMIT(inrow[col * RGB_PIXELSIZE + RGB_RED]);
      g = RANGE_LIMIT(inrow[col * RGB_PIXELSIZE + RGB_GREEN]);
      b = RANGE_LIMIT(inrow[col * RGB_PIXELSIZE + RGB_BLUE]);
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
 * Convert some rows of samples to the JPEG colorspace.
 * This version handles extended RGB->plain RGB conversion
 */

INLINE
LOCAL(void)
rgb_rgb_convert(j_compress_ptr cinfo, _JSAMPARRAY input_buf,
                _JSAMPIMAGE output_buf, JDIMENSION output_row, int num_rows)
{
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->image_width;
  JDIMENSION input_row = 0;
  _JSAMPROW * JCCOLEX_BIDI input_rows;
  _JSAMPARRAY * JCCOLEX_BIDI output_planes;
  _JSAMPROW * JCCOLEX_BIDI output_rows0;
  _JSAMPROW * JCCOLEX_BIDI output_rows1;
  _JSAMPROW * JCCOLEX_BIDI output_rows2;
  _JSAMPLE * JCCOLEX_BIDI inrow;
  _JSAMPLE * JCCOLEX_BIDI outrow0;
  _JSAMPLE * JCCOLEX_BIDI outrow1;
  _JSAMPLE * JCCOLEX_BIDI outrow2;

  if (num_rows <= 0)
    return;

  J_UNSAFE_BEGIN
  input_rows = J_FORGE_BIDI(_JSAMPROW *, input_buf, (JDIMENSION)num_rows);
  output_planes = J_FORGE_BIDI(_JSAMPARRAY *, output_buf, 3);
  J_UNSAFE_END;

  while (--num_rows >= 0) {
    J_UNSAFE_BEGIN
    inrow = J_FORGE_BIDI(_JSAMPLE *, input_rows[input_row],
                         num_cols * RGB_PIXELSIZE);
    output_rows0 = J_FORGE_BIDI(_JSAMPROW *, output_planes[0], output_row + 1);
    output_rows1 = J_FORGE_BIDI(_JSAMPROW *, output_planes[1], output_row + 1);
    output_rows2 = J_FORGE_BIDI(_JSAMPROW *, output_planes[2], output_row + 1);
    outrow0 = J_FORGE_BIDI(_JSAMPLE *, output_rows0[output_row], num_cols);
    outrow1 = J_FORGE_BIDI(_JSAMPLE *, output_rows1[output_row], num_cols);
    outrow2 = J_FORGE_BIDI(_JSAMPLE *, output_rows2[output_row], num_cols);
    J_UNSAFE_END;
    input_row++;
    output_row++;
    for (col = 0; col < num_cols; col++) {
      outrow0[col] = inrow[col * RGB_PIXELSIZE + RGB_RED];
      outrow1[col] = inrow[col * RGB_PIXELSIZE + RGB_GREEN];
      outrow2[col] = inrow[col * RGB_PIXELSIZE + RGB_BLUE];
    }
  }
}

#undef JCCOLEX_BIDI
