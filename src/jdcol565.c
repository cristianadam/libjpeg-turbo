/*
 * jdcol565.c
 *
 * This file was part of the Independent JPEG Group's software:
 * Copyright (C) 1991-1997, Thomas G. Lane.
 * Modifications:
 * Copyright (C) 2013, Linaro Limited.
 * Copyright (C) 2014-2015, 2022, 2026, D. R. Commander.
 * For conditions of distribution and use, see the accompanying README.ijg
 * file.
 *
 * This file contains output colorspace conversion routines.
 */

/* This file is included by jdcolor.c */


INLINE
LOCAL(void)
ycc_rgb565_convert_internal(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                            JDIMENSION input_row, _JSAMPARRAY output_buf,
                            int num_rows)
{
#if BITS_IN_JSAMPLE != 16
  my_cconvert_ptr cconvert = jdcolor_cconvert(cinfo);
  register int y, cb, cr;
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
  jdcolor_planes_view input_planes;
  jdcolor_rows_view input_rows0, input_rows1, input_rows2, output_rows;
  jdcolor_samples_view inrow0, inrow1, inrow2, outrow, range_limit;
  jdcolor_int_view Crrtab, Cbbtab;
  jdcolor_long_view Crgtab, Cbgtab;
  int row;
  SHIFT_TEMPS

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
  range_limit = J_FORGE_BIDI(_JSAMPLE *, jdcolext_range_base(cinfo),
                             5 * (_MAXJSAMPLE + 1) + _CENTERJSAMPLE);
  Crrtab = J_FORGE_BIDI(int *, cconvert->Cr_r_tab, _MAXJSAMPLE + 1);
  Cbbtab = J_FORGE_BIDI(int *, cconvert->Cb_b_tab, _MAXJSAMPLE + 1);
  Crgtab = J_FORGE_BIDI(JLONG *, cconvert->Cr_g_tab, _MAXJSAMPLE + 1);
  Cbgtab = J_FORGE_BIDI(JLONG *, cconvert->Cb_g_tab, _MAXJSAMPLE + 1);
  J_UNSAFE_END;

  for (row = 0; row < num_rows; row++) {
    JDIMENSION src_row = input_row + (JDIMENSION)row;
    JDIMENSION inpos = 0, outpos = 0, remaining = num_cols;
    J_UNSAFE_BEGIN
    inrow0 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[src_row], num_cols);
    inrow1 = J_FORGE_BIDI(_JSAMPLE *, input_rows1[src_row], num_cols);
    inrow2 = J_FORGE_BIDI(_JSAMPLE *, input_rows2[src_row], num_cols);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[row], num_cols * 2);
    J_UNSAFE_END;

    /* Preserve the original alignment-dependent pixel order.  Pair writes
     * use memcpy, so unaligned rows need no typed stores. */
    if (num_cols > 0 && jdcolor_565_unaligned(&outrow[0])) {
      JLONG rgb;
      unsigned int r, g, b;
      y = inrow0[inpos]; cb = inrow1[inpos]; cr = inrow2[inpos];
      r = JD_COLOR_RANGE(y + Crrtab[cr]);
      g = JD_COLOR_RANGE(y + ((int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr],
                                              SCALEBITS)));
      b = JD_COLOR_RANGE(y + Cbbtab[cb]);
      rgb = PACK_SHORT_565(r, g, b);
      jdcolor_write_565(&outrow[outpos], rgb);
      inpos++; outpos += 2; remaining--;
    }
    for (col = 0; col < (remaining >> 1); col++) {
      JLONG rgb, rgb2;
      unsigned int r, g, b;
      y = inrow0[inpos]; cb = inrow1[inpos]; cr = inrow2[inpos];
      r = JD_COLOR_RANGE(y + Crrtab[cr]);
      g = JD_COLOR_RANGE(y + ((int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr],
                                              SCALEBITS)));
      b = JD_COLOR_RANGE(y + Cbbtab[cb]);
      rgb = PACK_SHORT_565(r, g, b);
      y = inrow0[inpos + 1]; cb = inrow1[inpos + 1]; cr = inrow2[inpos + 1];
      r = JD_COLOR_RANGE(y + Crrtab[cr]);
      g = JD_COLOR_RANGE(y + ((int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr],
                                              SCALEBITS)));
      b = JD_COLOR_RANGE(y + Cbbtab[cb]);
      rgb2 = PACK_SHORT_565(r, g, b);
      jdcolor_write_565_pair(&outrow[outpos], PACK_TWO_PIXELS(rgb, rgb2));
      inpos += 2; outpos += 4;
    }
    if (remaining & 1) {
      JLONG rgb;
      unsigned int r, g, b;
      y = inrow0[inpos]; cb = inrow1[inpos]; cr = inrow2[inpos];
      r = JD_COLOR_RANGE(y + Crrtab[cr]);
      g = JD_COLOR_RANGE(y + ((int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr],
                                              SCALEBITS)));
      b = JD_COLOR_RANGE(y + Cbbtab[cb]);
      rgb = PACK_SHORT_565(r, g, b);
      jdcolor_write_565(&outrow[outpos], rgb);
    }
  }
#else
  ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
#endif
}


INLINE
LOCAL(void)
ycc_rgb565D_convert_internal(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                             JDIMENSION input_row, _JSAMPARRAY output_buf,
                             int num_rows)
{
#if BITS_IN_JSAMPLE != 16
  my_cconvert_ptr cconvert = jdcolor_cconvert(cinfo);
  register int y, cb, cr;
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
  jdcolor_planes_view input_planes;
  jdcolor_rows_view input_rows0, input_rows1, input_rows2, output_rows;
  jdcolor_samples_view inrow0, inrow1, inrow2, outrow, range_limit;
  jdcolor_int_view Crrtab, Cbbtab;
  jdcolor_long_view Crgtab, Cbgtab;
  int row;
  SHIFT_TEMPS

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
  range_limit = J_FORGE_BIDI(_JSAMPLE *, jdcolext_range_base(cinfo),
                             5 * (_MAXJSAMPLE + 1) + _CENTERJSAMPLE);
  Crrtab = J_FORGE_BIDI(int *, cconvert->Cr_r_tab, _MAXJSAMPLE + 1);
  Cbbtab = J_FORGE_BIDI(int *, cconvert->Cb_b_tab, _MAXJSAMPLE + 1);
  Crgtab = J_FORGE_BIDI(JLONG *, cconvert->Cr_g_tab, _MAXJSAMPLE + 1);
  Cbgtab = J_FORGE_BIDI(JLONG *, cconvert->Cb_g_tab, _MAXJSAMPLE + 1);
  J_UNSAFE_END;

  for (row = 0; row < num_rows; row++) {
    JDIMENSION src_row = input_row + (JDIMENSION)row;
    JDIMENSION inpos = 0, outpos = 0, remaining = num_cols;
    JLONG d0 = dither_matrix[(cinfo->output_scanline + (JDIMENSION)row) &
                             DITHER_MASK];
    J_UNSAFE_BEGIN
    inrow0 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[src_row], num_cols);
    inrow1 = J_FORGE_BIDI(_JSAMPLE *, input_rows1[src_row], num_cols);
    inrow2 = J_FORGE_BIDI(_JSAMPLE *, input_rows2[src_row], num_cols);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[row], num_cols * 2);
    J_UNSAFE_END;

    if (num_cols > 0 && jdcolor_565_unaligned(&outrow[0])) {
      JLONG rgb;
      unsigned int r, g, b;
      y = inrow0[inpos]; cb = inrow1[inpos]; cr = inrow2[inpos];
      r = JD_COLOR_RANGE(DITHER_565_R(y + Crrtab[cr], d0));
      g = JD_COLOR_RANGE(DITHER_565_G(y + ((int)RIGHT_SHIFT(
          Cbgtab[cb] + Crgtab[cr], SCALEBITS)), d0));
      b = JD_COLOR_RANGE(DITHER_565_B(y + Cbbtab[cb], d0));
      d0 = DITHER_ROTATE(d0);
      rgb = PACK_SHORT_565(r, g, b);
      jdcolor_write_565(&outrow[outpos], rgb);
      inpos++; outpos += 2; remaining--;
    }
    for (col = 0; col < (remaining >> 1); col++) {
      JLONG rgb, rgb2;
      unsigned int r, g, b;
      y = inrow0[inpos]; cb = inrow1[inpos]; cr = inrow2[inpos];
      r = JD_COLOR_RANGE(DITHER_565_R(y + Crrtab[cr], d0));
      g = JD_COLOR_RANGE(DITHER_565_G(y + ((int)RIGHT_SHIFT(
          Cbgtab[cb] + Crgtab[cr], SCALEBITS)), d0));
      b = JD_COLOR_RANGE(DITHER_565_B(y + Cbbtab[cb], d0));
      d0 = DITHER_ROTATE(d0);
      rgb = PACK_SHORT_565(r, g, b);
      y = inrow0[inpos + 1]; cb = inrow1[inpos + 1]; cr = inrow2[inpos + 1];
      r = JD_COLOR_RANGE(DITHER_565_R(y + Crrtab[cr], d0));
      g = JD_COLOR_RANGE(DITHER_565_G(y + ((int)RIGHT_SHIFT(
          Cbgtab[cb] + Crgtab[cr], SCALEBITS)), d0));
      b = JD_COLOR_RANGE(DITHER_565_B(y + Cbbtab[cb], d0));
      d0 = DITHER_ROTATE(d0);
      rgb2 = PACK_SHORT_565(r, g, b);
      jdcolor_write_565_pair(&outrow[outpos], PACK_TWO_PIXELS(rgb, rgb2));
      inpos += 2; outpos += 4;
    }
    if (remaining & 1) {
      JLONG rgb;
      unsigned int r, g, b;
      y = inrow0[inpos]; cb = inrow1[inpos]; cr = inrow2[inpos];
      r = JD_COLOR_RANGE(DITHER_565_R(y + Crrtab[cr], d0));
      g = JD_COLOR_RANGE(DITHER_565_G(y + ((int)RIGHT_SHIFT(
          Cbgtab[cb] + Crgtab[cr], SCALEBITS)), d0));
      b = JD_COLOR_RANGE(DITHER_565_B(y + Cbbtab[cb], d0));
      rgb = PACK_SHORT_565(r, g, b);
      jdcolor_write_565(&outrow[outpos], rgb);
    }
  }
#else
  ERREXIT(cinfo, JERR_CONVERSION_NOTIMPL);
#endif
}


INLINE
LOCAL(void)
rgb_rgb565_convert_internal(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                            JDIMENSION input_row, _JSAMPARRAY output_buf,
                            int num_rows)
{
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
  jdcolor_planes_view input_planes;
  jdcolor_rows_view input_rows0, input_rows1, input_rows2, output_rows;
  jdcolor_samples_view inrow0, inrow1, inrow2, outrow;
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
  J_UNSAFE_END;
  for (row = 0; row < num_rows; row++) {
    JDIMENSION src_row = input_row + (JDIMENSION)row;
    JDIMENSION inpos = 0, outpos = 0, remaining = num_cols;
    J_UNSAFE_BEGIN
    inrow0 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[src_row], num_cols);
    inrow1 = J_FORGE_BIDI(_JSAMPLE *, input_rows1[src_row], num_cols);
    inrow2 = J_FORGE_BIDI(_JSAMPLE *, input_rows2[src_row], num_cols);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[row], num_cols * 2);
    J_UNSAFE_END;
    if (num_cols > 0 && jdcolor_565_unaligned(&outrow[0])) {
      JLONG rgb;
      unsigned int r = inrow0[inpos], g = inrow1[inpos], b = inrow2[inpos];
      rgb = PACK_SHORT_565(r, g, b);
      jdcolor_write_565(&outrow[outpos], rgb);
      inpos++; outpos += 2; remaining--;
    }
    for (col = 0; col < (remaining >> 1); col++) {
      JLONG rgb, rgb2;
      unsigned int r = inrow0[inpos], g = inrow1[inpos], b = inrow2[inpos];
      rgb = PACK_SHORT_565(r, g, b);
      r = inrow0[inpos + 1]; g = inrow1[inpos + 1]; b = inrow2[inpos + 1];
      rgb2 = PACK_SHORT_565(r, g, b);
      jdcolor_write_565_pair(&outrow[outpos], PACK_TWO_PIXELS(rgb, rgb2));
      inpos += 2; outpos += 4;
    }
    if (remaining & 1) {
      JLONG rgb;
      unsigned int r = inrow0[inpos], g = inrow1[inpos], b = inrow2[inpos];
      rgb = PACK_SHORT_565(r, g, b);
      jdcolor_write_565(&outrow[outpos], rgb);
    }
  }
}


INLINE
LOCAL(void)
rgb_rgb565D_convert_internal(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                             JDIMENSION input_row, _JSAMPARRAY output_buf,
                             int num_rows)
{
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
  jdcolor_planes_view input_planes;
  jdcolor_rows_view input_rows0, input_rows1, input_rows2, output_rows;
  jdcolor_samples_view inrow0, inrow1, inrow2, outrow, range_limit;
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
  range_limit = J_FORGE_BIDI(_JSAMPLE *, jdcolext_range_base(cinfo),
                             5 * (_MAXJSAMPLE + 1) + _CENTERJSAMPLE);
  J_UNSAFE_END;
  for (row = 0; row < num_rows; row++) {
    JDIMENSION src_row = input_row + (JDIMENSION)row;
    JDIMENSION inpos = 0, outpos = 0, remaining = num_cols;
    JLONG d0 = dither_matrix[(cinfo->output_scanline + (JDIMENSION)row) &
                             DITHER_MASK];
    J_UNSAFE_BEGIN
    inrow0 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[src_row], num_cols);
    inrow1 = J_FORGE_BIDI(_JSAMPLE *, input_rows1[src_row], num_cols);
    inrow2 = J_FORGE_BIDI(_JSAMPLE *, input_rows2[src_row], num_cols);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[row], num_cols * 2);
    J_UNSAFE_END;
    if (num_cols > 0 && jdcolor_565_unaligned(&outrow[0])) {
      JLONG rgb;
      unsigned int r, g, b;
      r = JD_COLOR_RANGE(DITHER_565_R(inrow0[inpos], d0));
      g = JD_COLOR_RANGE(DITHER_565_G(inrow1[inpos], d0));
      b = JD_COLOR_RANGE(DITHER_565_B(inrow2[inpos], d0));
      d0 = DITHER_ROTATE(d0);
      rgb = PACK_SHORT_565(r, g, b);
      jdcolor_write_565(&outrow[outpos], rgb);
      inpos++; outpos += 2; remaining--;
    }
    for (col = 0; col < (remaining >> 1); col++) {
      JLONG rgb, rgb2;
      unsigned int r, g, b;
      r = JD_COLOR_RANGE(DITHER_565_R(inrow0[inpos], d0));
      g = JD_COLOR_RANGE(DITHER_565_G(inrow1[inpos], d0));
      b = JD_COLOR_RANGE(DITHER_565_B(inrow2[inpos], d0));
      d0 = DITHER_ROTATE(d0);
      rgb = PACK_SHORT_565(r, g, b);
      r = JD_COLOR_RANGE(DITHER_565_R(inrow0[inpos + 1], d0));
      g = JD_COLOR_RANGE(DITHER_565_G(inrow1[inpos + 1], d0));
      b = JD_COLOR_RANGE(DITHER_565_B(inrow2[inpos + 1], d0));
      d0 = DITHER_ROTATE(d0);
      rgb2 = PACK_SHORT_565(r, g, b);
      jdcolor_write_565_pair(&outrow[outpos], PACK_TWO_PIXELS(rgb, rgb2));
      inpos += 2; outpos += 4;
    }
    if (remaining & 1) {
      JLONG rgb;
      unsigned int r, g, b;
      r = JD_COLOR_RANGE(DITHER_565_R(inrow0[inpos], d0));
      g = JD_COLOR_RANGE(DITHER_565_G(inrow1[inpos], d0));
      b = JD_COLOR_RANGE(DITHER_565_B(inrow2[inpos], d0));
      rgb = PACK_SHORT_565(r, g, b);
      jdcolor_write_565(&outrow[outpos], rgb);
    }
  }
}


INLINE
LOCAL(void)
gray_rgb565_convert_internal(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                             JDIMENSION input_row, _JSAMPARRAY output_buf,
                             int num_rows)
{
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
  jdcolor_planes_view input_planes;
  jdcolor_rows_view input_rows, output_rows;
  jdcolor_samples_view inrow, outrow;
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
    JDIMENSION inpos = 0, outpos = 0, remaining = num_cols;
    J_UNSAFE_BEGIN
    inrow = J_FORGE_BIDI(_JSAMPLE *, input_rows[src_row], num_cols);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[row], num_cols * 2);
    J_UNSAFE_END;
    if (num_cols > 0 && jdcolor_565_unaligned(&outrow[0])) {
      JLONG rgb;
      unsigned int g = inrow[inpos];
      rgb = PACK_SHORT_565(g, g, g);
      jdcolor_write_565(&outrow[outpos], rgb);
      inpos++; outpos += 2; remaining--;
    }
    for (col = 0; col < (remaining >> 1); col++) {
      JLONG rgb, rgb2;
      unsigned int g = inrow[inpos];
      rgb = PACK_SHORT_565(g, g, g);
      g = inrow[inpos + 1];
      rgb2 = PACK_SHORT_565(g, g, g);
      jdcolor_write_565_pair(&outrow[outpos], PACK_TWO_PIXELS(rgb, rgb2));
      inpos += 2; outpos += 4;
    }
    if (remaining & 1) {
      JLONG rgb;
      unsigned int g = inrow[inpos];
      rgb = PACK_SHORT_565(g, g, g);
      jdcolor_write_565(&outrow[outpos], rgb);
    }
  }
}


INLINE
LOCAL(void)
gray_rgb565D_convert_internal(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                              JDIMENSION input_row, _JSAMPARRAY output_buf,
                              int num_rows)
{
  register JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
  jdcolor_planes_view input_planes;
  jdcolor_rows_view input_rows, output_rows;
  jdcolor_samples_view inrow, outrow, range_limit;
  int row;

  if (num_rows <= 0)
    return;
  J_UNSAFE_BEGIN
  input_planes = J_FORGE_BIDI(_JSAMPARRAY *, input_buf, 1);
  input_rows = J_FORGE_BIDI(_JSAMPROW *, input_planes[0],
                            input_row + (JDIMENSION)num_rows);
  output_rows = J_FORGE_BIDI(_JSAMPROW *, output_buf, (JDIMENSION)num_rows);
  range_limit = J_FORGE_BIDI(_JSAMPLE *, jdcolext_range_base(cinfo),
                             5 * (_MAXJSAMPLE + 1) + _CENTERJSAMPLE);
  J_UNSAFE_END;
  for (row = 0; row < num_rows; row++) {
    JDIMENSION src_row = input_row + (JDIMENSION)row;
    JDIMENSION inpos = 0, outpos = 0, remaining = num_cols;
    JLONG d0 = dither_matrix[(cinfo->output_scanline + (JDIMENSION)row) &
                             DITHER_MASK];
    J_UNSAFE_BEGIN
    inrow = J_FORGE_BIDI(_JSAMPLE *, input_rows[src_row], num_cols);
    outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[row], num_cols * 2);
    J_UNSAFE_END;
    if (num_cols > 0 && jdcolor_565_unaligned(&outrow[0])) {
      JLONG rgb;
      unsigned int g = JD_COLOR_RANGE(DITHER_565_R(inrow[inpos], d0));
      d0 = DITHER_ROTATE(d0);
      rgb = PACK_SHORT_565(g, g, g);
      jdcolor_write_565(&outrow[outpos], rgb);
      inpos++; outpos += 2; remaining--;
    }
    for (col = 0; col < (remaining >> 1); col++) {
      JLONG rgb, rgb2;
      unsigned int g = JD_COLOR_RANGE(DITHER_565_R(inrow[inpos], d0));
      d0 = DITHER_ROTATE(d0);
      rgb = PACK_SHORT_565(g, g, g);
      g = JD_COLOR_RANGE(DITHER_565_R(inrow[inpos + 1], d0));
      d0 = DITHER_ROTATE(d0);
      rgb2 = PACK_SHORT_565(g, g, g);
      jdcolor_write_565_pair(&outrow[outpos], PACK_TWO_PIXELS(rgb, rgb2));
      inpos += 2; outpos += 4;
    }
    if (remaining & 1) {
      JLONG rgb;
      unsigned int g = JD_COLOR_RANGE(DITHER_565_R(inrow[inpos], d0));
      rgb = PACK_SHORT_565(g, g, g);
      jdcolor_write_565(&outrow[outpos], rgb);
    }
  }
}
