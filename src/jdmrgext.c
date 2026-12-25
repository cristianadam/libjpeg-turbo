/*
 * jdmrgext.c
 *
 * This file was part of the Independent JPEG Group's software:
 * Copyright (C) 1994-1996, Thomas G. Lane.
 * libjpeg-turbo Modifications:
 * Copyright (C) 2011, 2015, 2020, 2022-2023, 2025, D. R. Commander.
 * For conditions of distribution and use, see the accompanying README.ijg
 * file.
 *
 * This file contains code for merged upsampling/color conversion.
 */

/* This file is included by jdmerge.c */


/*
 * Upsample and color convert for the case of 2:1 horizontal and 1:1 vertical.
 */

INLINE
LOCAL(void)
h2v1_merged_upsample(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                     JDIMENSION in_row_group_ctr, _JSAMPARRAY output_buf)
{
  my_merged_upsample_ptr upsample = jdmerge_upsample(cinfo);
  register int y, cred, cgreen, cblue;
  int cb, cr;
  JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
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
  outrow = J_FORGE_BIDI(_JSAMPLE *, output_rows[0],
                        num_cols * RGB_PIXELSIZE);
  J_UNSAFE_END;

  for (col = 0; col < num_cols; col++) {
    JDIMENSION chroma_col = col >> 1;
    cb = inrow1[chroma_col];
    cr = inrow2[chroma_col];
    cred = Crrtab[cr];
    cgreen = (int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr], SCALEBITS);
    cblue = Cbbtab[cb];
    y = inrow0[col];
    outrow[col * RGB_PIXELSIZE + RGB_RED] = JD_MERGE_RANGE(y + cred);
    outrow[col * RGB_PIXELSIZE + RGB_GREEN] = JD_MERGE_RANGE(y + cgreen);
    outrow[col * RGB_PIXELSIZE + RGB_BLUE] = JD_MERGE_RANGE(y + cblue);
#ifdef RGB_ALPHA
    outrow[col * RGB_PIXELSIZE + RGB_ALPHA] = _MAXJSAMPLE;
#endif
  }
}


/*
 * Upsample and color convert for the case of 2:1 horizontal and 2:1 vertical.
 */

INLINE
LOCAL(void)
h2v2_merged_upsample(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
                     JDIMENSION in_row_group_ctr, _JSAMPARRAY output_buf)
{
  my_merged_upsample_ptr upsample = jdmerge_upsample(cinfo);
  register int y, cred, cgreen, cblue;
  int cb, cr;
  JDIMENSION col;
  JDIMENSION num_cols = cinfo->output_width;
  JDIMENSION num_chroma = (num_cols + 1) / 2;
  jdmerge_planes_view input_planes;
  jdmerge_rows_view input_rows0, input_rows1, input_rows2, output_rows;
  jdmerge_samples_view inrow00, inrow01, inrow1, inrow2;
  jdmerge_samples_view outrow0, outrow1, range_limit;
  jdmerge_int_view Crrtab, Cbbtab;
  jdmerge_long_view Crgtab, Cbgtab;
  int row;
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
  outrow0 = J_FORGE_BIDI(_JSAMPLE *, output_rows[0],
                         num_cols * RGB_PIXELSIZE);
  outrow1 = J_FORGE_BIDI(_JSAMPLE *, output_rows[1],
                         num_cols * RGB_PIXELSIZE);
  J_UNSAFE_END;

  for (row = 0; row < 2; row++) {
    jdmerge_samples_view inrow = row == 0 ? inrow00 : inrow01;
    jdmerge_samples_view outrow = row == 0 ? outrow0 : outrow1;
    for (col = 0; col < num_cols; col++) {
      JDIMENSION chroma_col = col >> 1;
      cb = inrow1[chroma_col];
      cr = inrow2[chroma_col];
      cred = Crrtab[cr];
      cgreen = (int)RIGHT_SHIFT(Cbgtab[cb] + Crgtab[cr], SCALEBITS);
      cblue = Cbbtab[cb];
      y = inrow[col];
      outrow[col * RGB_PIXELSIZE + RGB_RED] = JD_MERGE_RANGE(y + cred);
      outrow[col * RGB_PIXELSIZE + RGB_GREEN] = JD_MERGE_RANGE(y + cgreen);
      outrow[col * RGB_PIXELSIZE + RGB_BLUE] = JD_MERGE_RANGE(y + cblue);
#ifdef RGB_ALPHA
      outrow[col * RGB_PIXELSIZE + RGB_ALPHA] = _MAXJSAMPLE;
#endif
    }
  }
}
