/*
 * jdcolext.c
 *
 * This file was part of the Independent JPEG Group's software:
 * Copyright (C) 1991-1997, Thomas G. Lane.
 * libjpeg-turbo Modifications:
 * Copyright (C) 2009, 2011, 2015, 2022-2023, 2025, D. R. Commander.
 * For conditions of distribution and use, see the accompanying README.ijg
 * file.
 *
 * This file contains output colorspace conversion routines.
 */


/* This file is included by jdcolor.c */


#ifdef __SAFE_C__
#define JDCOLEX_BIDI __bidi_indexable
#else
#define JDCOLEX_BIDI
#endif
#define JDCOLEX_RANGE(i) range_limit[(i) + (_MAXJSAMPLE + 1)]

/* The public converter and range-limit pointers are opaque views into
 * private, library-owned tables.  Keep both trust boundaries in small
 * helpers; the range helper also launders the pointer arithmetic needed to
 * include the table's negative-index prefix in the bounded view. */
#ifndef JDCOLEX_HELPERS
#define JDCOLEX_HELPERS
J_UNSAFE static INLINE my_cconvert_ptr
jdcolext_cconvert(j_decompress_ptr cinfo)
{
  return (my_cconvert_ptr)cinfo->cconvert;
}

J_UNSAFE static INLINE _JSAMPLE *
jdcolext_range_base(j_decompress_ptr cinfo)
{
  intptr_t address = (intptr_t)cinfo->sample_range_limit -
    (intptr_t)(_MAXJSAMPLE + 1) * sizeof(_JSAMPLE);
  return J_FORGE_SINGLE(_JSAMPLE *, (void *)address);
}
#endif


/*
 * Convert some rows of samples to the output colorspace.
 *
 * Note that we change from noninterleaved, one-plane-per-component format
 * to interleaved-pixel format.  The output buffer is therefore three times
 * as wide as the input buffer.
 * A starting row offset is provided only for the input buffer.  The caller
 * can easily adjust the passed output_buf value to accommodate any row
 * offset required on that side.
 */

INLINE
LOCAL(void)
ycc_rgb_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
#if BITS_IN_JSAMPLE != 16
  my_cconvert_ptr cconvert = jdcolext_cconvert(cinfo);
  register int y, cb, cr;
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
  JDIMENSION output_row = 0;
  _JSAMPARRAY * JDCOLEX_BIDI input_planes;
  _JSAMPROW * JDCOLEX_BIDI input_rows0;
  _JSAMPROW * JDCOLEX_BIDI input_rows1;
  _JSAMPROW * JDCOLEX_BIDI input_rows2;
  _JSAMPROW * JDCOLEX_BIDI output_rows;
  _JSAMPLE * JDCOLEX_BIDI inrow0;
  _JSAMPLE * JDCOLEX_BIDI inrow1;
  _JSAMPLE * JDCOLEX_BIDI inrow2;
  _JSAMPLE * JDCOLEX_BIDI outrow;
  _JSAMPLE * JDCOLEX_BIDI range_limit;
  int * JDCOLEX_BIDI Crrtab;
  int * JDCOLEX_BIDI Cbbtab;
  JLONG * JDCOLEX_BIDI Crgtab;
  JLONG * JDCOLEX_BIDI Cbgtab;
  SHIFT_TEMPS

  if (num_rows <= 0)
    return;

  /* The image has three planes, each with input_row + num_rows rows.  The
   * range table includes its negative-index prefix; all four color tables
   * have _MAXJSAMPLE + 1 entries. */
  J_UNSAFE_BEGIN
  input_planes = J_FORGE_BIDI(_JSAMPARRAY *, input_buf, 3);
  input_rows0 = J_FORGE_BIDI(_JSAMPROW *, input_planes[0],
                             input_row + (JDIMENSION)num_rows);
  input_rows1 = J_FORGE_BIDI(_JSAMPROW *, input_planes[1],
                             input_row + (JDIMENSION)num_rows);
  input_rows2 = J_FORGE_BIDI(_JSAMPROW *, input_planes[2],
                             input_row + (JDIMENSION)num_rows);
  output_rows = J_FORGE_BIDI(_JSAMPROW *, output_buf, (JDIMENSION)num_rows);
  range_limit = J_FORGE_BIDI(_JSAMPLE *, jdcolext_range_base(cinfo),
                             5 * (_MAXJSAMPLE + 1) + _CENTERJSAMPLE);
  Crrtab = J_FORGE_BIDI(int *, cconvert->Cr_r_tab, _MAXJSAMPLE + 1);
  Cbbtab = J_FORGE_BIDI(int *, cconvert->Cb_b_tab, _MAXJSAMPLE + 1);
  Crgtab = J_FORGE_BIDI(JLONG *, cconvert->Cr_g_tab, _MAXJSAMPLE + 1);
  Cbgtab = J_FORGE_BIDI(JLONG *, cconvert->Cb_g_tab, _MAXJSAMPLE + 1);
  J_UNSAFE_END;

  while (--num_rows >= 0) {
    J_UNSAFE_BEGIN
    inrow0 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[input_row], num_cols);
    inrow1 = J_FORGE_BIDI(_JSAMPLE *, input_rows1[input_row], num_cols);
    inrow2 = J_FORGE_BIDI(_JSAMPLE *, input_rows2[input_row], num_cols);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[output_row],
                          num_cols * RGB_PIXELSIZE);
    J_UNSAFE_END;
    input_row++;
    output_row++;
    for (col = 0; col < num_cols; col++) {
      y  = inrow0[col];
      cb = inrow1[col];
      cr = inrow2[col];
      /* Range-limiting is essential due to noise introduced by DCT losses. */
      outrow[col * RGB_PIXELSIZE + RGB_RED] =   JDCOLEX_RANGE(y + Crrtab[cr]);
      outrow[col * RGB_PIXELSIZE + RGB_GREEN] = JDCOLEX_RANGE(y +
                              ((int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr],
                                                SCALEBITS)));
      outrow[col * RGB_PIXELSIZE + RGB_BLUE] =  JDCOLEX_RANGE(y + Cbbtab[cb]);
      /* Set unused byte to _MAXJSAMPLE so it can be interpreted as an */
      /* opaque alpha channel value */
#ifdef RGB_ALPHA
      outrow[col * RGB_PIXELSIZE + RGB_ALPHA] = _MAXJSAMPLE;
#endif
    }
  }
#else
  ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
#endif
}


/*
 * Convert grayscale to RGB: just duplicate the graylevel three times.
 * This is provided to support applications that don't want to cope
 * with grayscale as a separate case.
 */

INLINE
LOCAL(void)
gray_rgb_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                 JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
  JDIMENSION output_row = 0;
  _JSAMPARRAY * JDCOLEX_BIDI input_planes;
  _JSAMPROW * JDCOLEX_BIDI input_rows;
  _JSAMPROW * JDCOLEX_BIDI output_rows;
  _JSAMPLE * JDCOLEX_BIDI inrow;
  _JSAMPLE * JDCOLEX_BIDI outrow;

  if (num_rows <= 0)
    return;

  J_UNSAFE_BEGIN
  input_planes = J_FORGE_BIDI(_JSAMPARRAY *, input_buf, 1);
  input_rows = J_FORGE_BIDI(_JSAMPROW *, input_planes[0],
                            input_row + (JDIMENSION)num_rows);
  output_rows = J_FORGE_BIDI(_JSAMPROW *, output_buf, (JDIMENSION)num_rows);
  J_UNSAFE_END;

  while (--num_rows >= 0) {
    J_UNSAFE_BEGIN
    inrow = J_FORGE_BIDI(_JSAMPLE *, input_rows[input_row], num_cols);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[output_row],
                          num_cols * RGB_PIXELSIZE);
    J_UNSAFE_END;
    input_row++;
    output_row++;
    for (col = 0; col < num_cols; col++) {
      outrow[col * RGB_PIXELSIZE + RGB_RED] = inrow[col];
      outrow[col * RGB_PIXELSIZE + RGB_GREEN] = inrow[col];
      outrow[col * RGB_PIXELSIZE + RGB_BLUE] = inrow[col];
      /* Set unused byte to _MAXJSAMPLE so it can be interpreted as an */
      /* opaque alpha channel value */
#ifdef RGB_ALPHA
      outrow[col * RGB_PIXELSIZE + RGB_ALPHA] = _MAXJSAMPLE;
#endif
    }
  }
}


/*
 * Convert RGB to extended RGB: just swap the order of source pixels
 */

INLINE
LOCAL(void)
rgb_rgb_convert(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                JDIMENSION input_row, _JSAMPARRAY output_buf, int num_rows)
{
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
  JDIMENSION output_row = 0;
  _JSAMPARRAY * JDCOLEX_BIDI input_planes;
  _JSAMPROW * JDCOLEX_BIDI input_rows0;
  _JSAMPROW * JDCOLEX_BIDI input_rows1;
  _JSAMPROW * JDCOLEX_BIDI input_rows2;
  _JSAMPROW * JDCOLEX_BIDI output_rows;
  _JSAMPLE * JDCOLEX_BIDI inrow0;
  _JSAMPLE * JDCOLEX_BIDI inrow1;
  _JSAMPLE * JDCOLEX_BIDI inrow2;
  _JSAMPLE * JDCOLEX_BIDI outrow;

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
  J_UNSAFE_END;

  while (--num_rows >= 0) {
    J_UNSAFE_BEGIN
    inrow0 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[input_row], num_cols);
    inrow1 = J_FORGE_BIDI(_JSAMPLE *, input_rows1[input_row], num_cols);
    inrow2 = J_FORGE_BIDI(_JSAMPLE *, input_rows2[input_row], num_cols);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[output_row],
                          num_cols * RGB_PIXELSIZE);
    J_UNSAFE_END;
    input_row++;
    output_row++;
    for (col = 0; col < num_cols; col++) {
      outrow[col * RGB_PIXELSIZE + RGB_RED] = inrow0[col];
      outrow[col * RGB_PIXELSIZE + RGB_GREEN] = inrow1[col];
      outrow[col * RGB_PIXELSIZE + RGB_BLUE] = inrow2[col];
      /* Set unused byte to _MAXJSAMPLE so it can be interpreted as an */
      /* opaque alpha channel value */
#ifdef RGB_ALPHA
      outrow[col * RGB_PIXELSIZE + RGB_ALPHA] = _MAXJSAMPLE;
#endif
    }
  }
}

#undef JDCOLEX_RANGE
#undef JDCOLEX_BIDI
