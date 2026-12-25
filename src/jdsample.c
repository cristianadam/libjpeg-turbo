/*
 * jdsample.c
 *
 * This file was part of the Independent JPEG Group's software:
 * Copyright (C) 1991-1996, Thomas G. Lane.
 * libjpeg-turbo Modifications:
 * Copyright 2009 Pierre Ossman <ossman@cendio.se> for Cendio AB
 * Copyright (C) 2010, 2015-2016, 2022, 2024-2026, D. R. Commander.
 * Copyright (C) 2015, Google, Inc.
 * Copyright (C) 2019-2020, Arm Limited.
 * For conditions of distribution and use, see the accompanying README.ijg
 * file.
 *
 * This file contains upsampling routines.
 *
 * Upsampling input data is counted in "row groups".  A row group is defined to
 * be (v_samp_factor * DCT_scaled_size / min_DCT_scaled_size) sample rows of
 * each component.  Upsampling will normally produce max_v_samp_factor rows of
 * each component from each row group (but this could vary if the upsampler is
 * applying a scale factor of its own).
 *
 * An excellent reference for image resampling is
 *   Digital Image Warping, George Wolberg, 1990.
 *   Pub. by IEEE Computer Society Press, Los Alamitos, CA. ISBN 0-8186-8944-7.
 */

#include "jinclude.h"
#include "jdsample.h"
#include <stdint.h>
#if J_SIMD_ENABLED
#include "../simd/jsimd.h"
#endif
#include "jpegapicomp.h"
#ifdef WITH_PROFILE
#include "tjutil.h"
#endif

/* The common record is the ABI prefix of jpeg_decompress_struct. */
J_UNSAFE static INLINE j_common_ptr
jdsample_common(j_decompress_ptr cinfo)
{
  return (j_common_ptr)cinfo;
}

/* Private and public upsamplers share an ABI prefix. */
J_UNSAFE static INLINE my_upsample_ptr
jdsample_upsample(struct jpeg_upsampler *p)
{
  return (my_upsample_ptr)p;
}

J_UNSAFE static INLINE my_upsample_ptr
jdsample_upsample_from_void(void *p)
{
  return (my_upsample_ptr)p;
}

static INLINE struct jpeg_memory_mgr *
jdsample_mem(j_decompress_ptr cinfo)
{
  if (cinfo->mem == NULL)
    J_SAFE_ABORT();
  return cinfo->mem;
}

#ifdef __SAFE_C__
typedef jpeg_component_info * __bidi_indexable jdsample_component_view;
typedef _JSAMPROW * __bidi_indexable jdsample_row_array_view;
typedef _JSAMPLE * __bidi_indexable jdsample_sample_view;
typedef _JSAMPARRAY * __bidi_indexable jdsample_image_view;
#else
typedef jpeg_component_info *jdsample_component_view;
typedef _JSAMPROW *jdsample_row_array_view;
typedef _JSAMPLE *jdsample_sample_view;
typedef _JSAMPARRAY *jdsample_image_view;
#endif

J_UNSAFE static INLINE jdsample_component_view
jdsample_components(j_decompress_ptr cinfo)
{
  if (cinfo->comp_info == NULL || cinfo->num_components <= 0)
    J_SAFE_ABORT();
  return J_FORGE_BIDI(jpeg_component_info *, cinfo->comp_info,
                      (size_t)cinfo->num_components);
}

J_UNSAFE static INLINE jdsample_image_view
jdsample_images(_JSAMPIMAGE p, size_t count)
{
  return J_FORGE_BIDI(_JSAMPARRAY *, p, count);
}

J_UNSAFE static INLINE jdsample_row_array_view
jdsample_rows(_JSAMPARRAY p, size_t count)
{
  return J_FORGE_BIDI(_JSAMPROW *, p, count);
}

J_UNSAFE static INLINE jdsample_sample_view
jdsample_samples(_JSAMPROW p, size_t count)
{
  return J_FORGE_BIDI(_JSAMPLE *, p, count);
}

/* Upsampler rows are allocated rounded up to the horizontal MCU factor. */
static INLINE size_t
jdsample_output_row_width(j_decompress_ptr cinfo)
{
  return (size_t)jround_up((long)cinfo->output_width,
                           (long)cinfo->max_h_samp_factor);
}

/* Input row arrays may expose a context cursor with negative adjacent rows.
 * The stored cursor has no bounds, so load the row-pointer slot using the main
 * controller's context contract, then forge exactly the requested sample row.
 * This is the trust boundary that plain pointer arithmetic cannot express. */
J_UNSAFE static INLINE jdsample_sample_view
jdsample_input_row(_JSAMPARRAY input, int row, size_t width)
{
  intptr_t address = (intptr_t)input + (intptr_t)row * sizeof(_JSAMPROW);
  _JSAMPROW *slot = J_FORGE_SINGLE(_JSAMPROW *, (void *)address);
  _JSAMPROW p = *slot;
  if (p == NULL)
    J_SAFE_ABORT();
  return J_FORGE_BIDI(_JSAMPLE *, p, width);
}

J_UNSAFE static INLINE _JSAMPARRAY
jdsample_offset_rows(_JSAMPARRAY p, intptr_t offset)
{
  intptr_t address = (intptr_t)p + offset * sizeof(_JSAMPROW);
  return J_FORGE_SINGLE(_JSAMPARRAY, (void *)address);
}

J_UNSAFE static INLINE _JSAMPARRAY *
jdsample_color_at(my_upsample_ptr upsample, int ci, int components)
{
  jdsample_image_view color = J_FORGE_BIDI
    (_JSAMPARRAY *, upsample->color_buf, (size_t)components);
  return &color[ci];
}

J_UNSAFE static INLINE void
jdsample_clear_output(_JSAMPARRAY *p)
{
  /* The no-op method deliberately invalidates the caller's color buffer. */
  *p = NULL;
}

J_UNSAFE static INLINE _JSAMPARRAY
jdsample_sarray_from_sarray(JSAMPARRAY p, size_t count)
{
  return J_FORGE_BIDI(_JSAMPROW *, p, count);
}

#undef ERREXIT
#define ERREXIT(cinfo, code) \
  ((cinfo)->err->msg_code = (code), \
   (*(cinfo)->err->error_exit) (jdsample_common(cinfo)))
#undef ERREXIT1
#define ERREXIT1(cinfo, code, p1) \
  ((cinfo)->err->msg_code = (code), \
   (cinfo)->err->msg_parm.i[0] = (p1), \
   (*(cinfo)->err->error_exit) (jdsample_common(cinfo)))



#if BITS_IN_JSAMPLE != 16 || defined(D_LOSSLESS_SUPPORTED)

/*
 * Initialize for an upsampling pass.
 */

METHODDEF(void)
start_pass_upsample(j_decompress_ptr cinfo)
{
  my_upsample_ptr upsample = jdsample_upsample(cinfo->upsample);

  /* Mark the conversion buffer empty */
  upsample->next_row_out = cinfo->max_v_samp_factor;
  /* Initialize total-height counter for detecting bottom of image */
  upsample->rows_to_go = cinfo->output_height;
}


/*
 * Control routine to do upsampling (and color conversion).
 *
 * In this version we upsample each component independently.
 * We upsample one row group into the conversion buffer, then apply
 * color conversion a row at a time.
 */

METHODDEF(void)
sep_upsample(j_decompress_ptr cinfo, _JSAMPIMAGE input_buf,
             JDIMENSION *in_row_group_ctr, JDIMENSION in_row_groups_avail,
             _JSAMPARRAY output_buf, JDIMENSION *out_row_ctr,
             JDIMENSION out_rows_avail)
{
  my_upsample_ptr upsample = jdsample_upsample(cinfo->upsample);
  int ci;
  jpeg_component_info *compptr;
  JDIMENSION num_rows;
  JDIMENSION out_offset;
  jdsample_component_view components;
  jdsample_image_view input;
  jdsample_row_array_view output;

  if (in_row_group_ctr == NULL || out_row_ctr == NULL ||
      input_buf == NULL || output_buf == NULL)
    J_SAFE_ABORT();
  components = jdsample_components(cinfo);
  input = jdsample_images(input_buf, (size_t)cinfo->num_components);
  output = jdsample_rows(output_buf, out_rows_avail);
  out_offset = *out_row_ctr;
  /* Fill the conversion buffer, if it's empty */
  if (upsample->next_row_out >= cinfo->max_v_samp_factor) {
    for (ci = 0; ci < cinfo->num_components; ci++) {
      _JSAMPARRAY input_cursor;
      compptr = &components[ci];
      input_cursor = jdsample_offset_rows
        (input[ci], (intptr_t)(*in_row_group_ctr * upsample->rowgroup_height[ci]));
      /* Invoke per-component upsample method.  Notice we pass a POINTER
       * to color_buf[ci], so that fullsize_upsample can change it.
       */
#ifdef WITH_PROFILE
      cinfo->master->start = getTime();
#endif
      (*upsample->methods[ci]) (cinfo, compptr,
        input_cursor, jdsample_color_at(upsample, ci, cinfo->num_components));
#ifdef WITH_PROFILE
      cinfo->master->upsample_elapsed += getTime() - cinfo->master->start;
      cinfo->master->upsample_msamples +=
        (double)cinfo->output_width * cinfo->max_v_samp_factor / 1000000.;
#endif
    }
    upsample->next_row_out = 0;
  }

  /* Color-convert and emit rows */

  /* How many we have in the buffer: */
  num_rows = (JDIMENSION)(cinfo->max_v_samp_factor - upsample->next_row_out);
  /* Not more than the distance to the end of the image.  Need this test
   * in case the image height is not a multiple of max_v_samp_factor:
   */
  if (num_rows > upsample->rows_to_go)
    num_rows = upsample->rows_to_go;
  /* And not more than what the client can accept: */
  out_rows_avail -= *out_row_ctr;
  if (num_rows > out_rows_avail)
    num_rows = out_rows_avail;

#ifdef WITH_PROFILE
  cinfo->master->start = getTime();
#endif
  if (cinfo->cconvert == NULL)
    J_SAFE_ABORT();
  (*cinfo->cconvert->_color_convert) (cinfo, upsample->color_buf,
                                      (JDIMENSION)upsample->next_row_out,
                                      output + out_offset,
                                      (int)num_rows);
#ifdef WITH_PROFILE
  cinfo->master->cconvert_elapsed += getTime() - cinfo->master->start;
  cinfo->master->cconvert_mpixels +=
    (double)cinfo->output_width * num_rows / 1000000.;
#endif

  /* Adjust counts */
  *out_row_ctr += num_rows;
  upsample->rows_to_go -= num_rows;
  upsample->next_row_out += num_rows;
  /* When the buffer is emptied, declare this input row group consumed */
  if (upsample->next_row_out >= cinfo->max_v_samp_factor)
    (*in_row_group_ctr)++;
}


/*
 * These are the routines invoked by sep_upsample to upsample values of a
 * single component.  One row group is processed per call.
 */


/*
 * For full-size components, we just make color_buf[ci] point at the
 * input buffer, and thus avoid copying any data.  Note that this is
 * safe only because sep_upsample doesn't declare the input row group
 * "consumed" until we are done color converting and emitting it.
 */

METHODDEF(void)
fullsize_upsample(j_decompress_ptr cinfo, jpeg_component_info *compptr,
                  _JSAMPARRAY input_data, _JSAMPARRAY *output_data_ptr)
{
  *output_data_ptr = input_data;
}


/*
 * This is a no-op version used for "uninteresting" components.
 * These components will not be referenced by color conversion.
 */

METHODDEF(void)
noop_upsample(j_decompress_ptr cinfo, jpeg_component_info *compptr,
              _JSAMPARRAY input_data, _JSAMPARRAY *output_data_ptr)
{
  jdsample_clear_output(output_data_ptr);
}


/*
 * This version handles any integral sampling ratios.
 * This is not used for typical JPEG files, so it need not be fast.  Nor, for
 * that matter, is it particularly accurate: the algorithm is simple
 * replication of the input sample onto the corresponding output components.
 * The hi-falutin sampling literature refers to this as a "box filter".  A box
 * filter tends to introduce visible artifacts, so if you are actually going to
 * use 3:1 or 4:1 sampling ratios you would be well advised to improve this
 * code.
 */

METHODDEF(void)
int_upsample(j_decompress_ptr cinfo, jpeg_component_info *compptr,
             _JSAMPARRAY input_data, _JSAMPARRAY *output_data_ptr)
{
  my_upsample_ptr upsample = jdsample_upsample(cinfo->upsample);
  _JSAMPARRAY output_data = *output_data_ptr;
  jdsample_row_array_view output;
  jdsample_sample_view in, out;
  register _JSAMPLE invalue;
  register int h;
  int h_expand, v_expand;
  int inrow, outrow;
  int out_col;
  size_t in_col, input_width;

  h_expand = upsample->h_expand[compptr->component_index];
  v_expand = upsample->v_expand[compptr->component_index];
  if (output_data == NULL)
    J_SAFE_ABORT();
  output = jdsample_rows(output_data, (size_t)cinfo->max_v_samp_factor);
  input_width = ((size_t)cinfo->output_width + (size_t)h_expand - 1) /
    (size_t)h_expand;

  inrow = outrow = 0;
  while (outrow < cinfo->max_v_samp_factor) {
    /* Generate one output row with proper horizontal expansion */
    in = jdsample_input_row(input_data, inrow, input_width);
    out = jdsample_samples(output[outrow], jdsample_output_row_width(cinfo));
    in_col = 0;
    out_col = 0;
    while (out_col < cinfo->output_width) {
      invalue = in[in_col++];
      for (h = 0; h < h_expand && out_col < cinfo->output_width; h++) {
        out[out_col++] = invalue;
      }
    }
    /* Generate any additional output rows by duplicating the first one */
    if (v_expand > 1) {
      _jcopy_sample_rows(output, outrow, output, outrow + 1,
                         v_expand - 1, cinfo->output_width);
    }
    inrow++;
    outrow += v_expand;
  }
}


/*
 * Fast processing for the common case of 2:1 horizontal and 1:1 vertical.
 * It's still a box filter.
 */

METHODDEF(void)
h2v1_upsample(j_decompress_ptr cinfo, jpeg_component_info *compptr,
              _JSAMPARRAY input_data, _JSAMPARRAY *output_data_ptr)
{
  _JSAMPARRAY output_data = *output_data_ptr;
  jdsample_row_array_view output;
  jdsample_sample_view in, out;
  register _JSAMPLE invalue;
  int inrow;
  int col;
  size_t input_width;

  if (output_data == NULL)
    J_SAFE_ABORT();
  output = jdsample_rows(output_data, (size_t)cinfo->max_v_samp_factor);
  input_width = ((size_t)cinfo->output_width + 1) / 2;
  for (inrow = 0; inrow < cinfo->max_v_samp_factor; inrow++) {
    in = jdsample_input_row(input_data, inrow, input_width);
    out = jdsample_samples(output[inrow], jdsample_output_row_width(cinfo));
    for (col = 0; col < cinfo->output_width; col += 2) {
      invalue = in[col / 2];
      out[col] = invalue;
      if (col + 1 < cinfo->output_width)
        out[col + 1] = invalue;
    }
  }
}


/*
 * Fast processing for the common case of 2:1 horizontal and 2:1 vertical.
 * It's still a box filter.
 */

METHODDEF(void)
h2v2_upsample(j_decompress_ptr cinfo, jpeg_component_info *compptr,
              _JSAMPARRAY input_data, _JSAMPARRAY *output_data_ptr)
{
  _JSAMPARRAY output_data = *output_data_ptr;
  jdsample_row_array_view output;
  jdsample_sample_view in, out;
  register _JSAMPLE invalue;
  int inrow, outrow;
  int col;
  size_t input_width;

  if (output_data == NULL)
    J_SAFE_ABORT();
  output = jdsample_rows(output_data, (size_t)cinfo->max_v_samp_factor);
  input_width = ((size_t)cinfo->output_width + 1) / 2;
  inrow = outrow = 0;
  while (outrow < cinfo->max_v_samp_factor) {
    in = jdsample_input_row(input_data, inrow, input_width);
    out = jdsample_samples(output[outrow], jdsample_output_row_width(cinfo));
    for (col = 0; col < cinfo->output_width; col += 2) {
      invalue = in[col / 2];
      out[col] = invalue;
      if (col + 1 < cinfo->output_width)
        out[col + 1] = invalue;
    }
    if (outrow + 1 < cinfo->max_v_samp_factor)
      _jcopy_sample_rows(output, outrow, output, outrow + 1, 1,
                         cinfo->output_width);
    inrow++;
    outrow += 2;
  }
}


/*
 * Fancy processing for the common case of 2:1 horizontal and 1:1 vertical.
 *
 * The upsampling algorithm is linear interpolation between component centers,
 * also known as a "triangle filter".  This is a good compromise between speed
 * and visual quality.  The centers of the output components are 1/4 and 3/4 of
 * the way between input component centers.
 *
 * A note about the "bias" calculations: when rounding fractional values to
 * integer, we do not want to always round 0.5 up to the next integer.
 * If we did that, we'd introduce a noticeable bias towards larger values.
 * Instead, this code is arranged so that 0.5 will be rounded up or down at
 * alternate pixel locations (a simple ordered dither pattern).
 */

METHODDEF(void)
h2v1_fancy_upsample(j_decompress_ptr cinfo, jpeg_component_info *compptr,
                    _JSAMPARRAY input_data, _JSAMPARRAY *output_data_ptr)
{
  _JSAMPARRAY output_data = *output_data_ptr;
  jdsample_row_array_view output;
  jdsample_sample_view in, out;
  register int invalue;
  register JDIMENSION colctr;
  int inrow;
  size_t in_pos, out_pos;

  if (output_data == NULL)
    J_SAFE_ABORT();
  output = jdsample_rows(output_data, (size_t)cinfo->max_v_samp_factor);
  for (inrow = 0; inrow < cinfo->max_v_samp_factor; inrow++) {
    in = jdsample_input_row(input_data, inrow,
                            (size_t)compptr->downsampled_width);
    out = jdsample_samples(output[inrow], jdsample_output_row_width(cinfo));
    /* Special case for first column */
    invalue = in[0];
    in_pos = 1;
    out_pos = 0;
    out[out_pos++] = (_JSAMPLE)invalue;
    out[out_pos++] = (_JSAMPLE)((invalue * 3 + in[1] + 2) >> 2);

    for (colctr = compptr->downsampled_width - 2; colctr > 0; colctr--) {
      /* General case: 3/4 * nearer component + 1/4 * further component */
      invalue = in[in_pos++] * 3;
      out[out_pos++] = (_JSAMPLE)((invalue + in[in_pos - 2] + 1) >> 2);
      out[out_pos++] = (_JSAMPLE)((invalue + in[in_pos] + 2) >> 2);
    }

    /* Special case for last column */
    invalue = in[in_pos];
    out[out_pos++] = (_JSAMPLE)((invalue * 3 + in[in_pos - 1] + 1) >> 2);
    out[out_pos] = (_JSAMPLE)invalue;
  }
}


/*
 * Fancy processing for 1:1 horizontal and 2:1 vertical (4:4:0 subsampling).
 *
 * This is a less common case, but it can be encountered when losslessly
 * rotating/transposing a JPEG file that uses 4:2:2 chroma subsampling.
 */

METHODDEF(void)
h1v2_fancy_upsample(j_decompress_ptr cinfo, jpeg_component_info *compptr,
                    _JSAMPARRAY input_data, _JSAMPARRAY *output_data_ptr)
{
  _JSAMPARRAY output_data = *output_data_ptr;
  jdsample_row_array_view output;
  jdsample_sample_view in0, in1, out;
#if BITS_IN_JSAMPLE == 8
  int thiscolsum, bias;
#else
  JLONG thiscolsum, bias;
#endif
  JDIMENSION colctr;
  int inrow, outrow, v;

  if (output_data == NULL)
    J_SAFE_ABORT();
  output = jdsample_rows(output_data, (size_t)cinfo->max_v_samp_factor);
  inrow = outrow = 0;
  while (outrow < cinfo->max_v_samp_factor) {
    for (v = 0; v < 2; v++) {
      /* inptr0 points to nearest input row, inptr1 points to next nearest */
      in0 = jdsample_input_row(input_data, inrow,
                               (size_t)compptr->downsampled_width);
      if (v == 0) {             /* next nearest is row above */
        in1 = jdsample_input_row(input_data, inrow - 1,
                                 (size_t)compptr->downsampled_width);
        bias = 1;
      } else {                  /* next nearest is row below */
        in1 = jdsample_input_row(input_data, inrow + 1,
                                 (size_t)compptr->downsampled_width);
        bias = 2;
      }
      out = jdsample_samples(output[outrow], jdsample_output_row_width(cinfo));
      outrow++;

      for (colctr = 0; colctr < compptr->downsampled_width; colctr++) {
        thiscolsum = in0[colctr] * 3 + in1[colctr];
        out[colctr] = (_JSAMPLE)((thiscolsum + bias) >> 2);
      }
    }
    inrow++;
  }
}


/*
 * Fancy processing for the common case of 2:1 horizontal and 2:1 vertical.
 * Again a triangle filter; see comments for h2v1 case, above.
 *
 * It is OK for us to reference the adjacent input rows because we demanded
 * context from the main buffer controller (see initialization code).
 */

METHODDEF(void)
h2v2_fancy_upsample(j_decompress_ptr cinfo, jpeg_component_info *compptr,
                    _JSAMPARRAY input_data, _JSAMPARRAY *output_data_ptr)
{
  _JSAMPARRAY output_data = *output_data_ptr;
  jdsample_row_array_view output;
  jdsample_sample_view in0, in1, out;
#if BITS_IN_JSAMPLE == 8
  register int thiscolsum, lastcolsum, nextcolsum;
#else
  register JLONG thiscolsum, lastcolsum, nextcolsum;
#endif
  register JDIMENSION colctr;
  int inrow, outrow, v;
  size_t in_pos, out_pos;

  if (output_data == NULL)
    J_SAFE_ABORT();
  output = jdsample_rows(output_data, (size_t)cinfo->max_v_samp_factor);
  inrow = outrow = 0;
  while (outrow < cinfo->max_v_samp_factor) {
    for (v = 0; v < 2; v++) {
      /* inptr0 points to nearest input row, inptr1 points to next nearest */
      in0 = jdsample_input_row(input_data, inrow,
                               (size_t)compptr->downsampled_width);
      if (v == 0)               /* next nearest is row above */
        in1 = jdsample_input_row(input_data, inrow - 1,
                                 (size_t)compptr->downsampled_width);
      else                      /* next nearest is row below */
        in1 = jdsample_input_row(input_data, inrow + 1,
                                 (size_t)compptr->downsampled_width);
      out = jdsample_samples(output[outrow], jdsample_output_row_width(cinfo));
      outrow++;
      /* Special case for first column */
      thiscolsum = in0[0] * 3 + in1[0];
      nextcolsum = in0[1] * 3 + in1[1];
      out[0] = (_JSAMPLE)((thiscolsum * 4 + 8) >> 4);
      out[1] = (_JSAMPLE)((thiscolsum * 3 + nextcolsum + 7) >> 4);
      lastcolsum = thiscolsum;  thiscolsum = nextcolsum;
      in_pos = 2;
      out_pos = 2;

      for (colctr = compptr->downsampled_width - 2; colctr > 0; colctr--) {
        /* General case: 3/4 * nearer component + 1/4 * further component in
         * each dimension, thus 9/16, 3/16, 3/16, 1/16 overall
         */
        nextcolsum = in0[in_pos] * 3 + in1[in_pos];
        in_pos++;
        out[out_pos++] = (_JSAMPLE)((thiscolsum * 3 + lastcolsum + 8) >> 4);
        out[out_pos++] = (_JSAMPLE)((thiscolsum * 3 + nextcolsum + 7) >> 4);
        lastcolsum = thiscolsum;  thiscolsum = nextcolsum;
      }

      /* Special case for last column */
      out[out_pos++] = (_JSAMPLE)((thiscolsum * 3 + lastcolsum + 8) >> 4);
      out[out_pos] = (_JSAMPLE)((thiscolsum * 4 + 7) >> 4);
    }
    inrow++;
  }
}


/*
 * Module initialization routine for upsampling.
 */

GLOBAL(void)
_jinit_upsampler(j_decompress_ptr cinfo)
{
  my_upsample_ptr upsample;
  int ci;
  jpeg_component_info *compptr;
  jdsample_component_view components;
  boolean need_buffer, do_fancy;
  int h_in_group, v_in_group, h_out_group, v_out_group;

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

  if (!cinfo->master->jinit_upsampler_no_alloc) {
    upsample = jdsample_upsample_from_void
      ((*jdsample_mem(cinfo)->alloc_small) (jdsample_common(cinfo), JPOOL_IMAGE,
                                             sizeof(my_upsampler)));
    cinfo->upsample = &upsample->pub;
    upsample->pub.start_pass = start_pass_upsample;
    upsample->pub._upsample = sep_upsample;
    upsample->pub.need_context_rows = FALSE; /* until we find out differently */
  } else
    upsample = jdsample_upsample(cinfo->upsample);

  if (cinfo->CCIR601_sampling)  /* this isn't supported */
    ERREXIT(cinfo, JERR_CCIR601_NOTIMPL);

  /* jdmainct.c doesn't support context rows when min_DCT_scaled_size = 1,
   * so don't ask for it.
   */
  do_fancy = cinfo->do_fancy_upsampling && cinfo->_min_DCT_scaled_size > 1;

  /* Verify we can handle the sampling factors, select per-component methods,
   * and create storage as needed.
   */
  components = jdsample_components(cinfo);
  for (ci = 0; ci < cinfo->num_components; ci++) {
    compptr = &components[ci];
    /* Compute size of an "input group" after IDCT scaling.  This many samples
     * are to be converted to max_h_samp_factor * max_v_samp_factor components.
     */
    h_in_group = (compptr->h_samp_factor * compptr->_DCT_scaled_size) /
                 cinfo->_min_DCT_scaled_size;
    v_in_group = (compptr->v_samp_factor * compptr->_DCT_scaled_size) /
                 cinfo->_min_DCT_scaled_size;
    h_out_group = cinfo->max_h_samp_factor;
    v_out_group = cinfo->max_v_samp_factor;
    upsample->rowgroup_height[ci] = v_in_group; /* save for use later */
    need_buffer = TRUE;
    if (!compptr->component_needed) {
      /* Don't bother to upsample an uninteresting component. */
      upsample->methods[ci] = noop_upsample;
      need_buffer = FALSE;
    } else if (h_in_group == h_out_group && v_in_group == v_out_group) {
      /* Fullsize components can be processed without any work. */
      upsample->methods[ci] = fullsize_upsample;
      need_buffer = FALSE;
    } else if (h_in_group * 2 == h_out_group && v_in_group == v_out_group) {
      /* Special cases for 2h1v upsampling */
      if (do_fancy && compptr->downsampled_width > 2) {
#if J_SIMD_ENABLED
        if (jsimd_set_h2v1_fancy_upsample(cinfo))
          upsample->methods[ci] = jsimd_h2v1_fancy_upsample;
        else
#endif
          upsample->methods[ci] = h2v1_fancy_upsample;
      } else {
#if J_SIMD_ENABLED
        if (jsimd_set_h2v1_upsample(cinfo))
          upsample->methods[ci] = jsimd_h2v1_upsample;
        else
#endif
          upsample->methods[ci] = h2v1_upsample;
      }
    } else if (h_in_group == h_out_group &&
               v_in_group * 2 == v_out_group && do_fancy) {
      /* Non-fancy upsampling is handled by the generic method */
#if J_SIMD_ENABLED && (SIMD_ARCHITECTURE == ARM64 || SIMD_ARCHITECTURE == ARM)
      if (jsimd_set_h1v2_fancy_upsample(cinfo))
        upsample->methods[ci] = jsimd_h1v2_fancy_upsample;
      else
#endif
        upsample->methods[ci] = h1v2_fancy_upsample;
      upsample->pub.need_context_rows = TRUE;
    } else if (h_in_group * 2 == h_out_group &&
               v_in_group * 2 == v_out_group) {
      /* Special cases for 2h2v upsampling */
      if (do_fancy && compptr->downsampled_width > 2) {
#if J_SIMD_ENABLED
        if (jsimd_set_h2v2_fancy_upsample(cinfo))
          upsample->methods[ci] = jsimd_h2v2_fancy_upsample;
        else
#endif
          upsample->methods[ci] = h2v2_fancy_upsample;
        upsample->pub.need_context_rows = TRUE;
      } else {
#if J_SIMD_ENABLED
        if (jsimd_set_h2v2_upsample(cinfo))
          upsample->methods[ci] = jsimd_h2v2_upsample;
        else
#endif
          upsample->methods[ci] = h2v2_upsample;
      }
    } else if ((h_out_group % h_in_group) == 0 &&
               (v_out_group % v_in_group) == 0) {
      /* Generic integral-factors upsampling method */
      upsample->methods[ci] = int_upsample;
      upsample->h_expand[ci] = (UINT8)(h_out_group / h_in_group);
      upsample->v_expand[ci] = (UINT8)(v_out_group / v_in_group);
    } else
      ERREXIT(cinfo, JERR_FRACT_SAMPLE_NOTIMPL);
    if (need_buffer && !cinfo->master->jinit_upsampler_no_alloc) {
      upsample->color_buf[ci] = jdsample_sarray_from_sarray
        ((*jdsample_mem(cinfo)->alloc_sarray)
         (jdsample_common(cinfo), JPOOL_IMAGE,
          (JDIMENSION)jround_up((long)cinfo->output_width,
                                (long)cinfo->max_h_samp_factor),
          (JDIMENSION)cinfo->max_v_samp_factor),
        (size_t)cinfo->max_v_samp_factor);
    }
  }
}

#endif /* BITS_IN_JSAMPLE != 16 || defined(D_LOSSLESS_SUPPORTED) */
