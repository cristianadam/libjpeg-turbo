/*
 * jdmrg565.c
 *
 * This file was part of the Independent JPEG Group's software:
 * Copyright (C) 1994-1996, Thomas G. Lane.
 * libjpeg-turbo Modifications:
 * Copyright (C) 2013, Linaro Limited.
 * Copyright (C) 2014-2015, 2018, 2020, 2022, D. R. Commander.
 * For conditions of distribution and use, see the accompanying README.ijg
 * file.
 *
 * This file contains code for merged upsampling/color conversion.
 */

/* This file is included by jdmerge.c */


INLINE
LOCAL(void)
h2v1_merged_upsample_565_internal(j_decompress_ptr cinfo,
                                  _JSAMPIMAGE input_buf,
                                  JDIMENSION in_row_group_ctr,
                                  _JSAMPARRAY output_buf)
{
  my_merged_upsample_ptr upsample = jdmerge_upsample(cinfo);
  register int y, cred, cgreen, cblue;
  int cb, cr;
  JDIMENSION pair, num_cols = cinfo->output_width;
  JDIMENSION num_chroma = (num_cols + 1) / 2;
  jdmerge_planes_view input_planes;
  jdmerge_rows_view input_rows0, input_rows1, input_rows2, output_rows;
  jdmerge_samples_view inrow0, inrow1, inrow2, outrow, range_limit;
  jdmerge_int_view Crrtab, Cbbtab;
  jdmerge_long_view Crgtab, Cbgtab;
  SHIFT_TEMPS

  J_UNSAFE_BEGIN
  input_planes = J_FORGE_BIDI(_JSAMPARRAY *, input_buf, 3);
  input_rows0 = J_FORGE_BIDI(_JSAMPROW *, input_planes[0],
                             in_row_group_ctr + 1);
  input_rows1 = J_FORGE_BIDI(_JSAMPROW *, input_planes[1],
                             in_row_group_ctr + 1);
  input_rows2 = J_FORGE_BIDI(_JSAMPROW *, input_planes[2],
                             in_row_group_ctr + 1);
  output_rows = J_FORGE_BIDI(_JSAMPROW *, output_buf, 1);
  range_limit = J_FORGE_BIDI(_JSAMPLE *, jdmerge_range_base(cinfo),
                             5 * (_MAXJSAMPLE + 1) + _CENTERJSAMPLE);
  Crrtab = J_FORGE_BIDI(int *, upsample->Cr_r_tab, _MAXJSAMPLE + 1);
  Cbbtab = J_FORGE_BIDI(int *, upsample->Cb_b_tab, _MAXJSAMPLE + 1);
  Crgtab = J_FORGE_BIDI(JLONG *, upsample->Cr_g_tab, _MAXJSAMPLE + 1);
  Cbgtab = J_FORGE_BIDI(JLONG *, upsample->Cb_g_tab, _MAXJSAMPLE + 1);
  inrow0 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[in_row_group_ctr], num_cols);
  inrow1 = J_FORGE_BIDI(_JSAMPLE *, input_rows1[in_row_group_ctr], num_chroma);
  inrow2 = J_FORGE_BIDI(_JSAMPLE *, input_rows2[in_row_group_ctr], num_chroma);
  outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[0], num_cols * 2);
  J_UNSAFE_END;

  for (pair = 0; pair < (num_cols >> 1); pair++) {
    JLONG rgb, rgb2;
    unsigned int r, g, b;
    cb = inrow1[pair]; cr = inrow2[pair];
    cred = Crrtab[cr];
    cgreen = (int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr], SCALEBITS);
    cblue = Cbbtab[cb];
    y = inrow0[pair * 2];
    r = JD_MERGE_RANGE(y + cred);
    g = JD_MERGE_RANGE(y + cgreen);
    b = JD_MERGE_RANGE(y + cblue);
    rgb = PACK_SHORT_565(r, g, b);
    y = inrow0[pair * 2 + 1];
    r = JD_MERGE_RANGE(y + cred);
    g = JD_MERGE_RANGE(y + cgreen);
    b = JD_MERGE_RANGE(y + cblue);
    rgb2 = PACK_SHORT_565(r, g, b);
    jdmerge_write_565_pair(&outrow[pair * 4], PACK_TWO_PIXELS(rgb, rgb2));
  }
  if (num_cols & 1) {
    JLONG rgb;
    unsigned int r, g, b;
    cb = inrow1[num_cols >> 1]; cr = inrow2[num_cols >> 1];
    cred = Crrtab[cr];
    cgreen = (int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr], SCALEBITS);
    cblue = Cbbtab[cb];
    y = inrow0[num_cols - 1];
    r = JD_MERGE_RANGE(y + cred);
    g = JD_MERGE_RANGE(y + cgreen);
    b = JD_MERGE_RANGE(y + cblue);
    rgb = PACK_SHORT_565(r, g, b);
    jdmerge_write_565(&outrow[(num_cols - 1) * 2], rgb);
  }
}


INLINE
LOCAL(void)
h2v1_merged_upsample_565D_internal(j_decompress_ptr cinfo,
                                   _JSAMPIMAGE input_buf,
                                   JDIMENSION in_row_group_ctr,
                                   _JSAMPARRAY output_buf)
{
  my_merged_upsample_ptr upsample = jdmerge_upsample(cinfo);
  register int y, cred, cgreen, cblue;
  int cb, cr;
  JDIMENSION pair, num_cols = cinfo->output_width;
  JDIMENSION num_chroma = (num_cols + 1) / 2;
  jdmerge_planes_view input_planes;
  jdmerge_rows_view input_rows0, input_rows1, input_rows2, output_rows;
  jdmerge_samples_view inrow0, inrow1, inrow2, outrow, range_limit;
  jdmerge_int_view Crrtab, Cbbtab;
  jdmerge_long_view Crgtab, Cbgtab;
  JLONG d0 = dither_matrix[cinfo->output_scanline & DITHER_MASK];
  SHIFT_TEMPS

  J_UNSAFE_BEGIN
  input_planes = J_FORGE_BIDI(_JSAMPARRAY *, input_buf, 3);
  input_rows0 = J_FORGE_BIDI(_JSAMPROW *, input_planes[0],
                             in_row_group_ctr + 1);
  input_rows1 = J_FORGE_BIDI(_JSAMPROW *, input_planes[1],
                             in_row_group_ctr + 1);
  input_rows2 = J_FORGE_BIDI(_JSAMPROW *, input_planes[2],
                             in_row_group_ctr + 1);
  output_rows = J_FORGE_BIDI(_JSAMPROW *, output_buf, 1);
  range_limit = J_FORGE_BIDI(_JSAMPLE *, jdmerge_range_base(cinfo),
                             5 * (_MAXJSAMPLE + 1) + _CENTERJSAMPLE);
  Crrtab = J_FORGE_BIDI(int *, upsample->Cr_r_tab, _MAXJSAMPLE + 1);
  Cbbtab = J_FORGE_BIDI(int *, upsample->Cb_b_tab, _MAXJSAMPLE + 1);
  Crgtab = J_FORGE_BIDI(JLONG *, upsample->Cr_g_tab, _MAXJSAMPLE + 1);
  Cbgtab = J_FORGE_BIDI(JLONG *, upsample->Cb_g_tab, _MAXJSAMPLE + 1);
  inrow0 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[in_row_group_ctr], num_cols);
  inrow1 = J_FORGE_BIDI(_JSAMPLE *, input_rows1[in_row_group_ctr], num_chroma);
  inrow2 = J_FORGE_BIDI(_JSAMPLE *, input_rows2[in_row_group_ctr], num_chroma);
  outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[0], num_cols * 2);
  J_UNSAFE_END;

  for (pair = 0; pair < (num_cols >> 1); pair++) {
    JLONG rgb, rgb2;
    unsigned int r, g, b;
    cb = inrow1[pair]; cr = inrow2[pair];
    cred = Crrtab[cr];
    cgreen = (int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr], SCALEBITS);
    cblue = Cbbtab[cb];
    y = inrow0[pair * 2];
    r = JD_MERGE_RANGE(DITHER_565_R(y + cred, d0));
    g = JD_MERGE_RANGE(DITHER_565_G(y + cgreen, d0));
    b = JD_MERGE_RANGE(DITHER_565_B(y + cblue, d0));
    d0 = DITHER_ROTATE(d0);
    rgb = PACK_SHORT_565(r, g, b);
    y = inrow0[pair * 2 + 1];
    r = JD_MERGE_RANGE(DITHER_565_R(y + cred, d0));
    g = JD_MERGE_RANGE(DITHER_565_G(y + cgreen, d0));
    b = JD_MERGE_RANGE(DITHER_565_B(y + cblue, d0));
    d0 = DITHER_ROTATE(d0);
    rgb2 = PACK_SHORT_565(r, g, b);
    jdmerge_write_565_pair(&outrow[pair * 4], PACK_TWO_PIXELS(rgb, rgb2));
  }
  if (num_cols & 1) {
    JLONG rgb;
    unsigned int r, g, b;
    cb = inrow1[num_cols >> 1]; cr = inrow2[num_cols >> 1];
    cred = Crrtab[cr];
    cgreen = (int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr], SCALEBITS);
    cblue = Cbbtab[cb];
    y = inrow0[num_cols - 1];
    r = JD_MERGE_RANGE(DITHER_565_R(y + cred, d0));
    g = JD_MERGE_RANGE(DITHER_565_G(y + cgreen, d0));
    b = JD_MERGE_RANGE(DITHER_565_B(y + cblue, d0));
    rgb = PACK_SHORT_565(r, g, b);
    jdmerge_write_565(&outrow[(num_cols - 1) * 2], rgb);
  }
}


INLINE
LOCAL(void)
h2v2_merged_upsample_565_internal(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                                  JDIMENSION in_row_group_ctr,
                                  _JSAMPARRAY output_buf)
{
  my_merged_upsample_ptr upsample = jdmerge_upsample(cinfo);
  register int y, cred, cgreen, cblue;
  int cb, cr;
  JDIMENSION pair, num_cols = cinfo->output_width;
  JDIMENSION num_chroma = (num_cols + 1) / 2;
  jdmerge_planes_view input_planes;
  jdmerge_rows_view input_rows0, input_rows1, input_rows2, output_rows;
  jdmerge_samples_view inrow00, inrow01, inrow1, inrow2;
  jdmerge_samples_view outrow0, outrow1, range_limit;
  jdmerge_int_view Crrtab, Cbbtab;
  jdmerge_long_view Crgtab, Cbgtab;
  SHIFT_TEMPS

  J_UNSAFE_BEGIN
  input_planes = J_FORGE_BIDI(_JSAMPARRAY *, input_buf, 3);
  input_rows0 = J_FORGE_BIDI(_JSAMPROW *, input_planes[0],
                             in_row_group_ctr * 2 + 2);
  input_rows1 = J_FORGE_BIDI(_JSAMPROW *, input_planes[1],
                             in_row_group_ctr + 1);
  input_rows2 = J_FORGE_BIDI(_JSAMPROW *, input_planes[2],
                             in_row_group_ctr + 1);
  output_rows = J_FORGE_BIDI(_JSAMPROW *, output_buf, 2);
  range_limit = J_FORGE_BIDI(_JSAMPLE *, jdmerge_range_base(cinfo),
                             5 * (_MAXJSAMPLE + 1) + _CENTERJSAMPLE);
  Crrtab = J_FORGE_BIDI(int *, upsample->Cr_r_tab, _MAXJSAMPLE + 1);
  Cbbtab = J_FORGE_BIDI(int *, upsample->Cb_b_tab, _MAXJSAMPLE + 1);
  Crgtab = J_FORGE_BIDI(JLONG *, upsample->Cr_g_tab, _MAXJSAMPLE + 1);
  Cbgtab = J_FORGE_BIDI(JLONG *, upsample->Cb_g_tab, _MAXJSAMPLE + 1);
  inrow00 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[in_row_group_ctr * 2],
                         num_cols);
  inrow01 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[in_row_group_ctr * 2 + 1],
                         num_cols);
  inrow1 = J_FORGE_BIDI(_JSAMPLE *, input_rows1[in_row_group_ctr], num_chroma);
  inrow2 = J_FORGE_BIDI(_JSAMPLE *, input_rows2[in_row_group_ctr], num_chroma);
  outrow0 = J_FORGE_BIDI(_JSAMPLE *, output_rows[0], num_cols * 2);
  outrow1 = J_FORGE_BIDI(_JSAMPLE *, output_rows[1], num_cols * 2);
  J_UNSAFE_END;

  for (pair = 0; pair < (num_cols >> 1); pair++) {
    JLONG rgb0, rgb1, rgb2, rgb3;
    unsigned int r, g, b;
    cb = inrow1[pair]; cr = inrow2[pair];
    cred = Crrtab[cr];
    cgreen = (int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr], SCALEBITS);
    cblue = Cbbtab[cb];
    y = inrow00[pair * 2];
    r = JD_MERGE_RANGE(y + cred); g = JD_MERGE_RANGE(y + cgreen);
    b = JD_MERGE_RANGE(y + cblue); rgb0 = PACK_SHORT_565(r, g, b);
    y = inrow00[pair * 2 + 1];
    r = JD_MERGE_RANGE(y + cred); g = JD_MERGE_RANGE(y + cgreen);
    b = JD_MERGE_RANGE(y + cblue); rgb1 = PACK_SHORT_565(r, g, b);
    jdmerge_write_565_pair(&outrow0[pair * 4], PACK_TWO_PIXELS(rgb0, rgb1));
    y = inrow01[pair * 2];
    r = JD_MERGE_RANGE(y + cred); g = JD_MERGE_RANGE(y + cgreen);
    b = JD_MERGE_RANGE(y + cblue); rgb2 = PACK_SHORT_565(r, g, b);
    y = inrow01[pair * 2 + 1];
    r = JD_MERGE_RANGE(y + cred); g = JD_MERGE_RANGE(y + cgreen);
    b = JD_MERGE_RANGE(y + cblue); rgb3 = PACK_SHORT_565(r, g, b);
    jdmerge_write_565_pair(&outrow1[pair * 4], PACK_TWO_PIXELS(rgb2, rgb3));
  }
  if (num_cols & 1) {
    JLONG rgb0, rgb1;
    unsigned int r, g, b;
    cb = inrow1[num_cols >> 1]; cr = inrow2[num_cols >> 1];
    cred = Crrtab[cr];
    cgreen = (int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr], SCALEBITS);
    cblue = Cbbtab[cb];
    y = inrow00[num_cols - 1];
    r = JD_MERGE_RANGE(y + cred); g = JD_MERGE_RANGE(y + cgreen);
    b = JD_MERGE_RANGE(y + cblue); rgb0 = PACK_SHORT_565(r, g, b);
    jdmerge_write_565(&outrow0[(num_cols - 1) * 2], rgb0);
    y = inrow01[num_cols - 1];
    r = JD_MERGE_RANGE(y + cred); g = JD_MERGE_RANGE(y + cgreen);
    b = JD_MERGE_RANGE(y + cblue); rgb1 = PACK_SHORT_565(r, g, b);
    jdmerge_write_565(&outrow1[(num_cols - 1) * 2], rgb1);
  }
}


INLINE
LOCAL(void)
h2v2_merged_upsample_565D_internal(j_decompress_ptr cinfo,
                                   _JSAMPIMAGE input_buf,
                                   JDIMENSION in_row_group_ctr,
                                   _JSAMPARRAY output_buf)
{
  my_merged_upsample_ptr upsample = jdmerge_upsample(cinfo);
  register int y, cred, cgreen, cblue;
  int cb, cr;
  JDIMENSION pair, num_cols = cinfo->output_width;
  JDIMENSION num_chroma = (num_cols + 1) / 2;
  jdmerge_planes_view input_planes;
  jdmerge_rows_view input_rows0, input_rows1, input_rows2, output_rows;
  jdmerge_samples_view inrow00, inrow01, inrow1, inrow2;
  jdmerge_samples_view outrow0, outrow1, range_limit;
  jdmerge_int_view Crrtab, Cbbtab;
  jdmerge_long_view Crgtab, Cbgtab;
  JLONG d0 = dither_matrix[cinfo->output_scanline & DITHER_MASK];
  JLONG d1 = dither_matrix[(cinfo->output_scanline + 1) & DITHER_MASK];
  SHIFT_TEMPS

  J_UNSAFE_BEGIN
  input_planes = J_FORGE_BIDI(_JSAMPARRAY *, input_buf, 3);
  input_rows0 = J_FORGE_BIDI(_JSAMPROW *, input_planes[0],
                             in_row_group_ctr * 2 + 2);
  input_rows1 = J_FORGE_BIDI(_JSAMPROW *, input_planes[1],
                             in_row_group_ctr + 1);
  input_rows2 = J_FORGE_BIDI(_JSAMPROW *, input_planes[2],
                             in_row_group_ctr + 1);
  output_rows = J_FORGE_BIDI(_JSAMPROW *, output_buf, 2);
  range_limit = J_FORGE_BIDI(_JSAMPLE *, jdmerge_range_base(cinfo),
                             5 * (_MAXJSAMPLE + 1) + _CENTERJSAMPLE);
  Crrtab = J_FORGE_BIDI(int *, upsample->Cr_r_tab, _MAXJSAMPLE + 1);
  Cbbtab = J_FORGE_BIDI(int *, upsample->Cb_b_tab, _MAXJSAMPLE + 1);
  Crgtab = J_FORGE_BIDI(JLONG *, upsample->Cr_g_tab, _MAXJSAMPLE + 1);
  Cbgtab = J_FORGE_BIDI(JLONG *, upsample->Cb_g_tab, _MAXJSAMPLE + 1);
  inrow00 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[in_row_group_ctr * 2],
                         num_cols);
  inrow01 = J_FORGE_BIDI(_JSAMPLE *, input_rows0[in_row_group_ctr * 2 + 1],
                         num_cols);
  inrow1 = J_FORGE_BIDI(_JSAMPLE *, input_rows1[in_row_group_ctr], num_chroma);
  inrow2 = J_FORGE_BIDI(_JSAMPLE *, input_rows2[in_row_group_ctr], num_chroma);
  outrow0 = J_FORGE_BIDI(_JSAMPLE *, output_rows[0], num_cols * 2);
  outrow1 = J_FORGE_BIDI(_JSAMPLE *, output_rows[1], num_cols * 2);
  J_UNSAFE_END;

  for (pair = 0; pair < (num_cols >> 1); pair++) {
    JLONG rgb0, rgb1, rgb2, rgb3;
    unsigned int r, g, b;
    cb = inrow1[pair]; cr = inrow2[pair];
    cred = Crrtab[cr];
    cgreen = (int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr], SCALEBITS);
    cblue = Cbbtab[cb];
    y = inrow00[pair * 2];
    r = JD_MERGE_RANGE(DITHER_565_R(y + cred, d0));
    g = JD_MERGE_RANGE(DITHER_565_G(y + cgreen, d0));
    b = JD_MERGE_RANGE(DITHER_565_B(y + cblue, d0));
    d0 = DITHER_ROTATE(d0); rgb0 = PACK_SHORT_565(r, g, b);
    y = inrow00[pair * 2 + 1];
    r = JD_MERGE_RANGE(DITHER_565_R(y + cred, d0));
    g = JD_MERGE_RANGE(DITHER_565_G(y + cgreen, d0));
    b = JD_MERGE_RANGE(DITHER_565_B(y + cblue, d0));
    d0 = DITHER_ROTATE(d0); rgb1 = PACK_SHORT_565(r, g, b);
    jdmerge_write_565_pair(&outrow0[pair * 4], PACK_TWO_PIXELS(rgb0, rgb1));
    y = inrow01[pair * 2];
    r = JD_MERGE_RANGE(DITHER_565_R(y + cred, d1));
    g = JD_MERGE_RANGE(DITHER_565_G(y + cgreen, d1));
    b = JD_MERGE_RANGE(DITHER_565_B(y + cblue, d1));
    d1 = DITHER_ROTATE(d1); rgb2 = PACK_SHORT_565(r, g, b);
    y = inrow01[pair * 2 + 1];
    r = JD_MERGE_RANGE(DITHER_565_R(y + cred, d1));
    g = JD_MERGE_RANGE(DITHER_565_G(y + cgreen, d1));
    b = JD_MERGE_RANGE(DITHER_565_B(y + cblue, d1));
    d1 = DITHER_ROTATE(d1); rgb3 = PACK_SHORT_565(r, g, b);
    jdmerge_write_565_pair(&outrow1[pair * 4], PACK_TWO_PIXELS(rgb2, rgb3));
  }
  if (num_cols & 1) {
    JLONG rgb0, rgb1;
    unsigned int r, g, b;
    cb = inrow1[num_cols >> 1]; cr = inrow2[num_cols >> 1];
    cred = Crrtab[cr];
    cgreen = (int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr], SCALEBITS);
    cblue = Cbbtab[cb];
    y = inrow00[num_cols - 1];
    r = JD_MERGE_RANGE(DITHER_565_R(y + cred, d0));
    g = JD_MERGE_RANGE(DITHER_565_G(y + cgreen, d0));
    b = JD_MERGE_RANGE(DITHER_565_B(y + cblue, d0));
    rgb0 = PACK_SHORT_565(r, g, b);
    jdmerge_write_565(&outrow0[(num_cols - 1) * 2], rgb0);
    y = inrow01[num_cols - 1];
    r = JD_MERGE_RANGE(DITHER_565_R(y + cred, d1));
    g = JD_MERGE_RANGE(DITHER_565_G(y + cgreen, d1));
    b = JD_MERGE_RANGE(DITHER_565_B(y + cblue, d1));
    rgb1 = PACK_SHORT_565(r, g, b);
    jdmerge_write_565(&outrow1[(num_cols - 1) * 2], rgb1);
  }
}
