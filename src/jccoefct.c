/*
 * jccoefct.c
 *
 * This file was part of the Independent JPEG Group's software:
 * Copyright (C) 1994-1997, Thomas G. Lane.
 * libjpeg-turbo Modifications:
 * Copyright (C) 2022, 2024-2025, D. R. Commander.
 * For conditions of distribution and use, see the accompanying README.ijg
 * file.
 *
 * This file contains the coefficient buffer controller for compression.
 * This controller is the top level of the lossy JPEG compressor proper.
 * The coefficient buffer lies between forward-DCT and entropy encoding steps.
 */

#define JPEG_INTERNALS
#include "jinclude.h"
#include "jpeglib.h"
#include "jsamplecomp.h"
#ifdef WITH_PROFILE
#include "tjutil.h"
#endif

/* The common record is the ABI prefix of jpeg_compress_struct. */
J_UNSAFE static INLINE j_common_ptr
jccoefct_common(j_compress_ptr cinfo)
{
  return (j_common_ptr)cinfo;
}

#ifdef __SAFE_C__
typedef JBLOCK * __bidi_indexable jccoefct_block_view;
typedef JBLOCKROW * __bidi_indexable jccoefct_buffer_view;
typedef _JSAMPARRAY * __bidi_indexable jccoefct_sample_image_view;
typedef _JSAMPROW * __bidi_indexable jccoefct_sample_array_view;
typedef jpeg_component_info * __bidi_indexable jccoefct_component_view;
#else
typedef JBLOCK *jccoefct_block_view;
typedef JBLOCKROW *jccoefct_buffer_view;
typedef _JSAMPARRAY *jccoefct_sample_image_view;
typedef _JSAMPROW *jccoefct_sample_array_view;
typedef jpeg_component_info *jccoefct_component_view;
#endif

/* Forge the allocation as coefficient blocks before exposing its rows. */
J_UNSAFE static INLINE jccoefct_block_view
jccoefct_blocks_from_void(void *p, size_t count)
{
#ifdef __SAFE_C__
  void * __bidi_indexable view;
#else
  void *view;
#endif
  view = J_FORGE_BYTES(void *, p, count * sizeof(JBLOCK));
  return (jccoefct_block_view)view;
}

#undef ERREXIT
#define ERREXIT(cinfo, code) \
  ((cinfo)->err->msg_code = (code), \
   (*(cinfo)->err->error_exit) (jccoefct_common(cinfo)))
#undef ERREXIT1
#define ERREXIT1(cinfo, code, p1) \
  ((cinfo)->err->msg_code = (code), \
   (cinfo)->err->msg_parm.i[0] = (p1), \
   (*(cinfo)->err->error_exit) (jccoefct_common(cinfo)))


/* We use a full-image coefficient buffer when doing Huffman optimization,
 * and also for writing multiple-scan JPEG files.  In all cases, the DCT
 * step is run during the first pass, and subsequent passes need only read
 * the buffered coefficients.
 */
#ifdef ENTROPY_OPT_SUPPORTED
#define FULL_COEF_BUFFER_SUPPORTED
#else
#ifdef C_MULTISCAN_FILES_SUPPORTED
#define FULL_COEF_BUFFER_SUPPORTED
#endif
#endif


/* Private buffer controller object */

typedef struct {
  struct jpeg_c_coef_controller pub; /* public fields */

  JDIMENSION iMCU_row_num;      /* iMCU row # within image */
  JDIMENSION mcu_ctr;           /* counts MCUs processed in current row */
  int MCU_vert_offset;          /* counts MCU rows within iMCU row */
  int MCU_rows_per_iMCU_row;    /* number of such rows needed */

  /* For single-pass compression, it's sufficient to buffer just one MCU
   * (although this may prove a bit slow in practice).  We allocate a
   * workspace of C_MAX_BLOCKS_IN_MCU coefficient blocks, and reuse it for each
   * MCU constructed and sent.  In multi-pass modes, this array points to the
   * current MCU's blocks within the virtual arrays.
   */
  JBLOCKROW MCU_buffer[C_MAX_BLOCKS_IN_MCU];

  /* In multi-pass modes, we need a virtual block array for each component. */
  struct jvirt_barray_control *J_NULLABLE whole_image[MAX_COMPONENTS];
} my_coef_controller;

typedef my_coef_controller *my_coef_ptr;

/* Private and public coefficient controllers share an ABI prefix. */
J_UNSAFE static INLINE my_coef_ptr
jccoefct_coef(struct jpeg_c_coef_controller *p)
{
  return (my_coef_ptr)p;
}

/* alloc_small returned one private coefficient controller. */
J_UNSAFE static INLINE my_coef_ptr
jccoefct_coef_from_void(void *p)
{
  return (my_coef_ptr)p;
}


/* Forward declarations */
METHODDEF(boolean) compress_data(j_compress_ptr cinfo, _JSAMPIMAGE input_buf);
#ifdef FULL_COEF_BUFFER_SUPPORTED
METHODDEF(boolean) compress_first_pass(j_compress_ptr cinfo,
                                       _JSAMPIMAGE input_buf);
METHODDEF(boolean) compress_output(j_compress_ptr cinfo,
                                   _JSAMPIMAGE input_buf);
#endif


LOCAL(void)
start_iMCU_row(j_compress_ptr cinfo)
/* Reset within-iMCU-row counters for a new row */
{
  my_coef_ptr coef = jccoefct_coef(cinfo->coef);
  jpeg_component_info *J_NULLABLE comp = cinfo->cur_comp_info[0];

  /* In an interleaved scan, an MCU row is the same as an iMCU row.
   * In a noninterleaved scan, an iMCU row has v_samp_factor MCU rows.
   * But at the bottom of the image, process only what's left.
   */
  if (cinfo->comps_in_scan > 1) {
    coef->MCU_rows_per_iMCU_row = 1;
  } else {
    if (comp == NULL)
      J_SAFE_ABORT();
    if (coef->iMCU_row_num < (cinfo->total_iMCU_rows - 1))
      coef->MCU_rows_per_iMCU_row = comp->v_samp_factor;
    else
      coef->MCU_rows_per_iMCU_row = comp->last_row_height;
  }

  coef->mcu_ctr = 0;
  coef->MCU_vert_offset = 0;
}


/*
 * Initialize for a processing pass.
 */

METHODDEF(void)
start_pass_coef(j_compress_ptr cinfo, J_BUF_MODE pass_mode)
{
  my_coef_ptr coef = jccoefct_coef(cinfo->coef);

  coef->iMCU_row_num = 0;
  start_iMCU_row(cinfo);

  switch (pass_mode) {
  case JBUF_PASS_THRU:
    if (coef->whole_image[0] != NULL)
      ERREXIT(cinfo, JERR_BAD_BUFFER_MODE);
    coef->pub._compress_data = compress_data;
    break;
#ifdef FULL_COEF_BUFFER_SUPPORTED
  case JBUF_SAVE_AND_PASS:
    if (coef->whole_image[0] == NULL)
      ERREXIT(cinfo, JERR_BAD_BUFFER_MODE);
    coef->pub._compress_data = compress_first_pass;
    break;
  case JBUF_CRANK_DEST:
    if (coef->whole_image[0] == NULL)
      ERREXIT(cinfo, JERR_BAD_BUFFER_MODE);
    coef->pub._compress_data = compress_output;
    break;
#endif
  default:
    ERREXIT(cinfo, JERR_BAD_BUFFER_MODE);
    break;
  }
}


/*
 * Process some data in the single-pass case.
 * We process the equivalent of one fully interleaved MCU row ("iMCU" row)
 * per call, ie, v_samp_factor block rows for each component in the image.
 * Returns TRUE if the iMCU row is completed, FALSE if suspended.
 *
 * NB: input_buf contains a plane for each component in image,
 * which we index according to the component's SOF position.
 */

METHODDEF(boolean)
compress_data(j_compress_ptr cinfo, _JSAMPIMAGE input_buf)
{
  my_coef_ptr coef = jccoefct_coef(cinfo->coef);
  JDIMENSION MCU_col_num;       /* index of current MCU within row */
  JDIMENSION last_MCU_col = cinfo->MCUs_per_row - 1;
  JDIMENSION last_iMCU_row = cinfo->total_iMCU_rows - 1;
  int blkn, bi, ci, yindex, yoffset, blockcnt;
  JDIMENSION ypos, xpos;
  jpeg_component_info *compptr;
  jccoefct_sample_image_view input;
  jccoefct_sample_array_view samples;
  jccoefct_block_view coef_blocks;

  if (input_buf == NULL)
    J_SAFE_ABORT();
  /* The API supplies one row-pointer array per image component. */
  J_UNSAFE_BEGIN
  input = J_FORGE_BIDI(_JSAMPARRAY *, input_buf,
                       (size_t)cinfo->num_components);
  J_UNSAFE_END;

  /* Loop to write as much as one whole iMCU row */
  for (yoffset = coef->MCU_vert_offset; yoffset < coef->MCU_rows_per_iMCU_row;
       yoffset++) {
    for (MCU_col_num = coef->mcu_ctr; MCU_col_num <= last_MCU_col;
         MCU_col_num++) {
      /* Determine where data comes from in input_buf and do the DCT thing.
       * Each call on forward_DCT processes a horizontal row of DCT blocks
       * as wide as an MCU; we rely on having allocated the MCU_buffer[] blocks
       * sequentially.  Dummy blocks at the right or bottom edge are filled in
       * specially.  The data in them does not matter for image reconstruction,
       * so we fill them with values that will encode to the smallest amount of
       * data, viz: all zeroes in the AC entries, DC entries equal to previous
       * block's DC value.  (Thanks to Thomas Kinsman for this idea.)
       */
      blkn = 0;
      for (ci = 0; ci < cinfo->comps_in_scan; ci++) {
        compptr = cinfo->cur_comp_info[ci];
        if (compptr == NULL)
          J_SAFE_ABORT();
        blockcnt = (MCU_col_num < last_MCU_col) ? compptr->MCU_width :
                                                  compptr->last_col_width;
        xpos = MCU_col_num * compptr->MCU_sample_width;
        ypos = yoffset * DCTSIZE; /* ypos == (yoffset+yindex) * DCTSIZE */
        for (yindex = 0; yindex < compptr->MCU_height; yindex++) {
          if (coef->iMCU_row_num < last_iMCU_row ||
              yoffset + yindex < compptr->last_row_height) {
            /* Each input plane contains one maximum-height iMCU row. */
            J_UNSAFE_BEGIN
            samples = J_FORGE_BIDI(_JSAMPROW *,
                                   input[compptr->component_index],
                                   (size_t)cinfo->max_v_samp_factor * DCTSIZE);
            coef_blocks = J_FORGE_BIDI(JBLOCK *, coef->MCU_buffer[blkn],
                                       (size_t)compptr->MCU_width);
            J_UNSAFE_END;
            (*cinfo->fdct->_forward_DCT) (cinfo, compptr,
                                          samples, coef_blocks,
                                          ypos, xpos, (JDIMENSION)blockcnt);
            if (blockcnt < compptr->MCU_width) {
              /* Create some dummy blocks at the right edge of the image. */
              jzero_far(coef_blocks + blockcnt,
                        (compptr->MCU_width - blockcnt) * sizeof(JBLOCK));
              for (bi = blockcnt; bi < compptr->MCU_width; bi++) {
                coef_blocks[bi][0] = coef_blocks[bi - 1][0];
              }
            }
          } else {
            /* Create a row of dummy blocks at the bottom of the image. */
            J_UNSAFE_BEGIN
            coef_blocks = J_FORGE_BIDI(JBLOCK *, coef->MCU_buffer[blkn],
                                       (size_t)compptr->MCU_width);
            J_UNSAFE_END;
            jzero_far(coef_blocks,
                      compptr->MCU_width * sizeof(JBLOCK));
            for (bi = 0; bi < compptr->MCU_width; bi++) {
              coef_blocks[bi][0] =
                coef->MCU_buffer[blkn - 1][0][0];
            }
          }
          blkn += compptr->MCU_width;
          ypos += DCTSIZE;
        }
      }
      /* Try to write the MCU.  In event of a suspension failure, we will
       * re-DCT the MCU on restart (a bit inefficient, could be fixed...)
       */
#ifdef WITH_PROFILE
      cinfo->master->start = getTime();
#endif
      if (!(*cinfo->entropy->encode_mcu) (cinfo, coef->MCU_buffer)) {
        /* Suspension forced; update state counters and exit */
        coef->MCU_vert_offset = yoffset;
        coef->mcu_ctr = MCU_col_num;
#ifdef WITH_PROFILE
        cinfo->master->entropy_elapsed += getTime() - cinfo->master->start;
        cinfo->master->entropy_mcoeffs +=
          (double)cinfo->blocks_in_MCU * DCTSIZE2 / 1000000.;
#endif
        return FALSE;
      }
#ifdef WITH_PROFILE
      cinfo->master->entropy_elapsed += getTime() - cinfo->master->start;
      cinfo->master->entropy_mcoeffs +=
        (double)cinfo->blocks_in_MCU * DCTSIZE2 / 1000000.;
#endif
    }
    /* Completed an MCU row, but perhaps not an iMCU row */
    coef->mcu_ctr = 0;
  }
  /* Completed the iMCU row, advance counters for next one */
  coef->iMCU_row_num++;
  start_iMCU_row(cinfo);
  return TRUE;
}


#ifdef FULL_COEF_BUFFER_SUPPORTED

/*
 * Process some data in the first pass of a multi-pass case.
 * We process the equivalent of one fully interleaved MCU row ("iMCU" row)
 * per call, ie, v_samp_factor block rows for each component in the image.
 * This amount of data is read from the source buffer, DCT'd and quantized,
 * and saved into the virtual arrays.  We also generate suitable dummy blocks
 * as needed at the right and lower edges.  (The dummy blocks are constructed
 * in the virtual arrays, which have been padded appropriately.)  This makes
 * it possible for subsequent passes not to worry about real vs. dummy blocks.
 *
 * We must also emit the data to the entropy encoder.  This is conveniently
 * done by calling compress_output() after we've loaded the current strip
 * of the virtual arrays.
 *
 * NB: input_buf contains a plane for each component in image.  All
 * components are DCT'd and loaded into the virtual arrays in this pass.
 * However, it may be that only a subset of the components are emitted to
 * the entropy encoder during this first pass; be careful about looking
 * at the scan-dependent variables (MCU dimensions, etc).
 */

METHODDEF(boolean)
compress_first_pass(j_compress_ptr cinfo, _JSAMPIMAGE input_buf)
{
  my_coef_ptr coef = jccoefct_coef(cinfo->coef);
  JDIMENSION last_iMCU_row = cinfo->total_iMCU_rows - 1;
  JDIMENSION blocks_across, MCUs_across, MCUindex;
  int bi, ci, h_samp_factor, block_row, block_rows, ndummy;
  JCOEF lastDC;
  jpeg_component_info *compptr;
  jccoefct_component_view components;
  jccoefct_buffer_view buffer;
  jccoefct_block_view thisblockrow, lastblockrow;
  jccoefct_sample_image_view input;
  jccoefct_sample_array_view samples;
  JBLOCKARRAY accessed;

  if (cinfo->mem == NULL || cinfo->comp_info == NULL || input_buf == NULL)
    J_SAFE_ABORT();
  /* The component and input arrays have num_components elements. */
  J_UNSAFE_BEGIN
  components = J_FORGE_BIDI(jpeg_component_info *, cinfo->comp_info,
                            (size_t)cinfo->num_components);
  input = J_FORGE_BIDI(_JSAMPARRAY *, input_buf,
                       (size_t)cinfo->num_components);
  J_UNSAFE_END;

  for (ci = 0; ci < cinfo->num_components; ci++) {
    compptr = &components[ci];
    /* Align the virtual buffer for this component. */
    accessed = (*cinfo->mem->access_virt_barray)
      (jccoefct_common(cinfo), coef->whole_image[ci],
       coef->iMCU_row_num * compptr->v_samp_factor,
       (JDIMENSION)compptr->v_samp_factor, TRUE);
    /* The access call returns v_samp_factor rows. */
    J_UNSAFE_BEGIN
    buffer = J_FORGE_BIDI(JBLOCKROW *, accessed,
                          (size_t)compptr->v_samp_factor);
    J_UNSAFE_END;
    /* Count non-dummy DCT block rows in this iMCU row. */
    if (coef->iMCU_row_num < last_iMCU_row)
      block_rows = compptr->v_samp_factor;
    else {
      /* NB: can't use last_row_height here, since may not be set! */
      block_rows = (int)(compptr->height_in_blocks % compptr->v_samp_factor);
      if (block_rows == 0) block_rows = compptr->v_samp_factor;
    }
    blocks_across = compptr->width_in_blocks;
    h_samp_factor = compptr->h_samp_factor;
    /* Count number of dummy blocks to be added at the right margin. */
    ndummy = (int)(blocks_across % h_samp_factor);
    if (ndummy > 0)
      ndummy = h_samp_factor - ndummy;
    /* Perform DCT for all non-dummy blocks in this iMCU row.  Each call
     * on forward_DCT processes a complete horizontal row of DCT blocks.
     */
    for (block_row = 0; block_row < block_rows; block_row++) {
      J_UNSAFE_BEGIN
      thisblockrow = J_FORGE_BIDI(JBLOCK *, buffer[block_row],
                                  (size_t)(blocks_across + ndummy));
      samples = J_FORGE_BIDI(_JSAMPROW *, input[ci],
                             (size_t)cinfo->max_v_samp_factor * DCTSIZE);
      J_UNSAFE_END;
      (*cinfo->fdct->_forward_DCT) (cinfo, compptr,
                                    samples, thisblockrow,
                                    (JDIMENSION)(block_row * DCTSIZE),
                                    (JDIMENSION)0, blocks_across);
      if (ndummy > 0) {
        /* Create dummy blocks at the right edge of the image. */
        jzero_far(thisblockrow + blocks_across, ndummy * sizeof(JBLOCK));
        lastDC = thisblockrow[blocks_across - 1][0];
        for (bi = 0; bi < ndummy; bi++) {
          thisblockrow[blocks_across + bi][0] = lastDC;
        }
      }
    }
    /* If at end of image, create dummy block rows as needed.
     * The tricky part here is that within each MCU, we want the DC values
     * of the dummy blocks to match the last real block's DC value.
     * This squeezes a few more bytes out of the resulting file...
     */
    if (coef->iMCU_row_num == last_iMCU_row) {
      blocks_across += ndummy;  /* include lower right corner */
      MCUs_across = blocks_across / h_samp_factor;
      for (block_row = block_rows; block_row < compptr->v_samp_factor;
           block_row++) {
        J_UNSAFE_BEGIN
        thisblockrow = J_FORGE_BIDI(JBLOCK *, buffer[block_row],
                                    (size_t)blocks_across);
        lastblockrow = J_FORGE_BIDI(JBLOCK *, buffer[block_row - 1],
                                    (size_t)blocks_across);
        J_UNSAFE_END;
        jzero_far(thisblockrow, (size_t)(blocks_across * sizeof(JBLOCK)));
        for (MCUindex = 0; MCUindex < MCUs_across; MCUindex++) {
          lastDC = lastblockrow[MCUindex * h_samp_factor +
                                h_samp_factor - 1][0];
          for (bi = 0; bi < h_samp_factor; bi++) {
            thisblockrow[MCUindex * h_samp_factor + bi][0] = lastDC;
          }
        }
      }
    }
  }
  /* NB: compress_output will increment iMCU_row_num if successful.
   * A suspension return will result in redoing all the work above next time.
   */

  /* Emit data to the entropy encoder, sharing code with subsequent passes */
  return compress_output(cinfo, input_buf);
}


/*
 * Process some data in subsequent passes of a multi-pass case.
 * We process the equivalent of one fully interleaved MCU row ("iMCU" row)
 * per call, ie, v_samp_factor block rows for each component in the scan.
 * The data is obtained from the virtual arrays and fed to the entropy coder.
 * Returns TRUE if the iMCU row is completed, FALSE if suspended.
 *
 * NB: input_buf is ignored; it is likely to be a NULL pointer.
 */

METHODDEF(boolean)
compress_output(j_compress_ptr cinfo, _JSAMPIMAGE input_buf)
{
  my_coef_ptr coef = jccoefct_coef(cinfo->coef);
  JDIMENSION MCU_col_num;       /* index of current MCU within row */
  int blkn, ci, xindex, yindex, yoffset;
  JDIMENSION start_col;
  jccoefct_buffer_view buffer[MAX_COMPS_IN_SCAN];
  jccoefct_block_view row_view;
  jpeg_component_info *compptr;
  JBLOCKARRAY accessed;

  (void)input_buf;
  if (cinfo->mem == NULL)
    J_SAFE_ABORT();

  /* Align the virtual buffers for the components used in this scan.
   * NB: during first pass, this is safe only because the buffers will
   * already be aligned properly, so jmemmgr.c won't need to do any I/O.
   */
  for (ci = 0; ci < cinfo->comps_in_scan; ci++) {
    compptr = cinfo->cur_comp_info[ci];
    if (compptr == NULL)
      J_SAFE_ABORT();
    accessed = (*cinfo->mem->access_virt_barray)
      (jccoefct_common(cinfo), coef->whole_image[compptr->component_index],
       coef->iMCU_row_num * compptr->v_samp_factor,
       (JDIMENSION)compptr->v_samp_factor, FALSE);
    J_UNSAFE_BEGIN
    buffer[ci] = J_FORGE_BIDI(JBLOCKROW *, accessed,
                              (size_t)compptr->v_samp_factor);
    J_UNSAFE_END;
  }

  /* Loop to process one whole iMCU row */
  for (yoffset = coef->MCU_vert_offset; yoffset < coef->MCU_rows_per_iMCU_row;
       yoffset++) {
    for (MCU_col_num = coef->mcu_ctr; MCU_col_num < cinfo->MCUs_per_row;
         MCU_col_num++) {
      /* Construct list of pointers to DCT blocks belonging to this MCU */
      blkn = 0;                 /* index of current DCT block within MCU */
      for (ci = 0; ci < cinfo->comps_in_scan; ci++) {
        compptr = cinfo->cur_comp_info[ci];
        if (compptr == NULL)
          J_SAFE_ABORT();
        start_col = MCU_col_num * compptr->MCU_width;
        for (yindex = 0; yindex < compptr->MCU_height; yindex++) {
          J_UNSAFE_BEGIN
          row_view = J_FORGE_BIDI(JBLOCK *, buffer[ci][yindex + yoffset],
                                  (size_t)(start_col + compptr->MCU_width));
          J_UNSAFE_END;
          for (xindex = 0; xindex < compptr->MCU_width; xindex++) {
            coef->MCU_buffer[blkn++] = &row_view[start_col + xindex];
          }
        }
      }
      /* Try to write the MCU. */
#ifdef WITH_PROFILE
      cinfo->master->start = getTime();
#endif
      if (!(*cinfo->entropy->encode_mcu) (cinfo, coef->MCU_buffer)) {
        /* Suspension forced; update state counters and exit */
        coef->MCU_vert_offset = yoffset;
        coef->mcu_ctr = MCU_col_num;
#ifdef WITH_PROFILE
        cinfo->master->entropy_elapsed += getTime() - cinfo->master->start;
        cinfo->master->entropy_mcoeffs +=
          (double)cinfo->blocks_in_MCU * DCTSIZE2 / 1000000.;
#endif
        return FALSE;
      }
#ifdef WITH_PROFILE
      cinfo->master->entropy_elapsed += getTime() - cinfo->master->start;
      cinfo->master->entropy_mcoeffs +=
        (double)cinfo->blocks_in_MCU * DCTSIZE2 / 1000000.;
#endif
    }
    /* Completed an MCU row, but perhaps not an iMCU row */
    coef->mcu_ctr = 0;
  }
  /* Completed the iMCU row, advance counters for next one */
  coef->iMCU_row_num++;
  start_iMCU_row(cinfo);
  return TRUE;
}

#endif /* FULL_COEF_BUFFER_SUPPORTED */


/*
 * Initialize coefficient buffer controller.
 */

GLOBAL(void)
_jinit_c_coef_controller(j_compress_ptr cinfo, boolean need_full_buffer)
{
  my_coef_ptr coef;

  if (cinfo->data_precision != BITS_IN_JSAMPLE)
    ERREXIT1(cinfo, JERR_BAD_PRECISION, cinfo->data_precision);
  if (cinfo->mem == NULL)
    J_SAFE_ABORT();

  coef = jccoefct_coef_from_void
    ((*cinfo->mem->alloc_small) (jccoefct_common(cinfo), JPOOL_IMAGE,
                                sizeof(my_coef_controller)));
  memset(coef, 0, sizeof(my_coef_controller));
  cinfo->coef = &coef->pub;
  coef->pub.start_pass = start_pass_coef;

  /* Create the coefficient buffer. */
  if (need_full_buffer) {
#ifdef FULL_COEF_BUFFER_SUPPORTED
    /* Allocate a full-image virtual array for each component, */
    /* padded to a multiple of samp_factor DCT blocks in each direction. */
    int ci;
    jpeg_component_info *compptr;
    jccoefct_component_view components;

    if (cinfo->comp_info == NULL)
      J_SAFE_ABORT();
    J_UNSAFE_BEGIN
    components = J_FORGE_BIDI(jpeg_component_info *, cinfo->comp_info,
                              (size_t)cinfo->num_components);
    J_UNSAFE_END;
    for (ci = 0; ci < cinfo->num_components; ci++) {
      compptr = &components[ci];
      coef->whole_image[ci] = (*cinfo->mem->request_virt_barray)
        (jccoefct_common(cinfo), JPOOL_IMAGE, FALSE,
         (JDIMENSION)jround_up((long)compptr->width_in_blocks,
                               (long)compptr->h_samp_factor),
         (JDIMENSION)jround_up((long)compptr->height_in_blocks,
                               (long)compptr->v_samp_factor),
         (JDIMENSION)compptr->v_samp_factor);
    }
#else
    ERREXIT(cinfo, JERR_BAD_BUFFER_MODE);
#endif
  } else {
    /* We only need a single-MCU buffer. */
    jccoefct_block_view buffer;
    int i;

    buffer = jccoefct_blocks_from_void
      ((*cinfo->mem->alloc_large) (jccoefct_common(cinfo), JPOOL_IMAGE,
                                   C_MAX_BLOCKS_IN_MCU * sizeof(JBLOCK)),
       C_MAX_BLOCKS_IN_MCU);
    for (i = 0; i < C_MAX_BLOCKS_IN_MCU; i++) {
      coef->MCU_buffer[i] = &buffer[i];
    }
    coef->whole_image[0] = NULL; /* flag for no virtual arrays */
  }
}
