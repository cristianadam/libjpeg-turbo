/*
 * jdmainct.c
 *
 * This file was part of the Independent JPEG Group's software:
 * Copyright (C) 1994-1996, Thomas G. Lane.
 * libjpeg-turbo Modifications:
 * Copyright (C) 2010, 2016, 2022, 2024, 2026, D. R. Commander.
 * For conditions of distribution and use, see the accompanying README.ijg
 * file.
 *
 * This file contains the main buffer controller for decompression.
 * The main buffer lies between the JPEG decompressor proper and the
 * post-processor; it holds downsampled data in the JPEG colorspace.
 *
 * Note that this code is bypassed in raw-data mode, since the application
 * supplies the equivalent of the main buffer in that case.
 */

#include "jinclude.h"
#define JPEG_INTERNALS
#include "jpeglib.h"
#include "jpegapicomp.h"
#include "jsamplecomp.h"
#include <stdint.h>

/* Private layout and context states are kept local while the header's static
 * pointer-list helper is replaced with bounded Safe C code below. */
typedef struct {
  struct jpeg_d_main_controller pub;
  _JSAMPARRAY buffer[MAX_COMPONENTS];
  boolean buffer_full;
  JDIMENSION rowgroup_ctr;
  _JSAMPIMAGE xbuffer[2];
  int whichptr;
  int context_state;
  JDIMENSION rowgroups_avail;
  JDIMENSION iMCU_row_ctr;
} my_main_controller;

typedef my_main_controller *my_main_ptr;

#define CTX_PREPARE_FOR_IMCU    0
#define CTX_PROCESS_IMCU        1
#define CTX_POSTPONED_ROW       2

/* The common record is the ABI prefix of jpeg_decompress_struct. */
J_UNSAFE static INLINE j_common_ptr
jdmainct_common(j_decompress_ptr cinfo)
{
  return (j_common_ptr)cinfo;
}

/* Private and public main controllers share an ABI prefix. */
J_UNSAFE static INLINE my_main_ptr
jdmainct_main(struct jpeg_d_main_controller *p)
{
  return (my_main_ptr)p;
}

J_UNSAFE static INLINE my_main_ptr
jdmainct_main_from_void(void *p)
{
  return (my_main_ptr)p;
}

static INLINE struct jpeg_memory_mgr *
jdmainct_mem(j_decompress_ptr cinfo)
{
  if (cinfo->mem == NULL)
    J_SAFE_ABORT();
  return cinfo->mem;
}

#ifdef __SAFE_C__
typedef jpeg_component_info * __bidi_indexable jdmainct_component_view;
typedef _JSAMPROW * __bidi_indexable jdmainct_row_view;
typedef _JSAMPARRAY * __bidi_indexable jdmainct_image_view;
#else
typedef jpeg_component_info *jdmainct_component_view;
typedef _JSAMPROW *jdmainct_row_view;
typedef _JSAMPARRAY *jdmainct_image_view;
#endif

J_UNSAFE static INLINE jdmainct_component_view
jdmainct_components(j_decompress_ptr cinfo)
{
  if (cinfo->comp_info == NULL || cinfo->num_components <= 0)
    J_SAFE_ABORT();
  return J_FORGE_BIDI(jpeg_component_info *, cinfo->comp_info,
                      (size_t)cinfo->num_components);
}

/* Stored funny-pointer cursors are plain API pointers and do not retain their
 * allocation bounds.  This allocation-time helper trusts the layout established
 * by alloc_funny_pointers; ordinary pointer arithmetic cannot express that
 * boundary in Safe C. */
J_UNSAFE static INLINE _JSAMPARRAY
jdmainct_offset_rows(_JSAMPARRAY p, int offset)
{
  uintptr_t address = (uintptr_t)p;
  return J_FORGE_SINGLE(_JSAMPARRAY,
                        (void *)(address + (uintptr_t)offset * sizeof(_JSAMPROW)));
}

static INLINE _JSAMPIMAGE
jdmainct_ximage(my_main_ptr main_ptr, int which)
{
  return which == 0 ? main_ptr->xbuffer[0] : main_ptr->xbuffer[1];
}

J_UNSAFE static INLINE _JSAMPARRAY
jdmainct_xbuf_get(my_main_ptr main_ptr, int which, int ci, int components)
{
  _JSAMPIMAGE image = jdmainct_ximage(main_ptr, which);
  jdmainct_image_view images;
  if (image == NULL)
    J_SAFE_ABORT();
  images = J_FORGE_BIDI(_JSAMPARRAY *, image, (size_t)components);
  return images[ci];
}

J_UNSAFE static INLINE void
jdmainct_xbuf_set(my_main_ptr main_ptr, int which, int ci, int components,
                  _JSAMPARRAY p)
{
  _JSAMPIMAGE image = jdmainct_ximage(main_ptr, which);
  jdmainct_image_view images;
  if (image == NULL)
    J_SAFE_ABORT();
  images = J_FORGE_BIDI(_JSAMPARRAY *, image, (size_t)components);
  images[ci] = p;
}

J_UNSAFE static INLINE jdmainct_row_view
jdmainct_rows(_JSAMPARRAY p, size_t count)
{
  return J_FORGE_BIDI(_JSAMPROW *, p, count);
}

J_UNSAFE static INLINE jdmainct_image_view
jdmainct_images(_JSAMPIMAGE p, size_t count)
{
  return J_FORGE_BIDI(_JSAMPARRAY *, p, count);
}

J_UNSAFE static INLINE _JSAMPIMAGE
jdmainct_image_at(jdmainct_image_view p, size_t index)
{
  return &p[index];
}

/* Recover one funny-pointer list and forge exactly its rgroup*(M+4) slots.
 * The allocator reserves two such lists and exposes a cursor rgroup rows into
 * each list for negative context indices.  The stored cursor has no bounds, so
 * the allocation-time layout is the trust boundary for recovering its base. */
J_UNSAFE static INLINE jdmainct_row_view
jdmainct_xbuf_view(my_main_ptr main_ptr, int which, int ci, int components,
                   int rgroup, int M)
{
  _JSAMPARRAY p = jdmainct_xbuf_get(main_ptr, which, ci, components);
  uintptr_t address;
  if (p == NULL)
    J_SAFE_ABORT();
  address = (uintptr_t)p - (uintptr_t)rgroup * sizeof(_JSAMPROW);
  return J_FORGE_BIDI(_JSAMPROW *, (void *)address,
                      (size_t)(rgroup * (M + 4)));
}

/* The allocator returns a row-pointer array with the requested row count. */
J_UNSAFE static INLINE _JSAMPARRAY
jdmainct_sarray_from_void(void *p, size_t count)
{
#ifdef __SAFE_C__
  void * __bidi_indexable view;
#else
  void *view;
#endif
  view = J_FORGE_BYTES(void *, (void *)p, count * sizeof(_JSAMPROW));
  return (_JSAMPARRAY)view;
}

J_UNSAFE static INLINE _JSAMPIMAGE
jdmainct_simage_from_void(void *p, size_t count)
{
#ifdef __SAFE_C__
  void * __bidi_indexable view;
#else
  void *view;
#endif
  view = J_FORGE_BYTES(void *, p, count * sizeof(_JSAMPARRAY));
  return (_JSAMPIMAGE)view;
}

J_UNSAFE static INLINE _JSAMPARRAY
jdmainct_sarray_from_sarray(JSAMPARRAY p, size_t count)
{
  return J_FORGE_BIDI(_JSAMPROW *, p, count);
}

#undef ERREXIT
#define ERREXIT(cinfo, code) \
  ((cinfo)->err->msg_code = (code), \
   (*(cinfo)->err->error_exit) (jdmainct_common(cinfo)))
#undef ERREXIT1
#define ERREXIT1(cinfo, code, p1) \
  ((cinfo)->err->msg_code = (code), \
   (cinfo)->err->msg_parm.i[0] = (p1), \
   (*(cinfo)->err->error_exit) (jdmainct_common(cinfo)))


#if BITS_IN_JSAMPLE != 16 || defined(D_LOSSLESS_SUPPORTED)

/*
 * In the current system design, the main buffer need never be a full-image
 * buffer; any full-height buffers will be found inside the coefficient,
 * difference, or postprocessing controllers.  Nonetheless, the main controller
 * is not trivial.  Its responsibility is to provide context rows for
 * upsampling/rescaling, and doing this in an efficient fashion is a bit
 * tricky.
 *
 * Postprocessor input data is counted in "row groups".  A row group
 * is defined to be (v_samp_factor * DCT_scaled_size / min_DCT_scaled_size)
 * sample rows of each component.  (We require DCT_scaled_size values to be
 * chosen such that these numbers are integers.  In practice DCT_scaled_size
 * values will likely be powers of two, so we actually have the stronger
 * condition that DCT_scaled_size / min_DCT_scaled_size is an integer.)
 * Upsampling will typically produce max_v_samp_factor rows of each component
 * from each row group (times any additional scale factor that the upsampler is
 * applying).
 *
 * The coefficient or difference controller will deliver data to us one iMCU
 * row at a time; each iMCU row contains v_samp_factor * DCT_scaled_size sample
 * rows, or exactly min_DCT_scaled_size row groups.  (This amount of data
 * corresponds to one row of MCUs when the image is fully interleaved.)  Note
 * that the number of sample rows varies across components, but the number of
 * row groups does not.  Some garbage sample rows may be included in the last
 * iMCU row at the bottom of the image.
 *
 * Depending on the vertical scaling algorithm used, the upsampler may need
 * access to the sample row(s) above and below its current input row group.
 * The upsampler is required to set need_context_rows TRUE at global selection
 * time if so.  When need_context_rows is FALSE, this controller can simply
 * obtain one iMCU row at a time from the coefficient or difference controller
 * and dole it out as row groups to the postprocessor.
 *
 * When need_context_rows is TRUE, this controller guarantees that the buffer
 * passed to postprocessing contains at least one row group's worth of samples
 * above and below the row group(s) being processed.  Note that the context
 * rows "above" the first passed row group appear at negative row offsets in
 * the passed buffer.  At the top and bottom of the image, the required
 * context rows are manufactured by duplicating the first or last real sample
 * row; this avoids having special cases in the upsampling inner loops.
 *
 * The amount of context is fixed at one row group just because that's a
 * convenient number for this controller to work with.  The existing
 * upsamplers really only need one sample row of context.  An upsampler
 * supporting arbitrary output rescaling might wish for more than one row
 * group of context when shrinking the image; tough, we don't handle that.
 * (This is justified by the assumption that downsizing will be handled mostly
 * by adjusting the DCT_scaled_size values, so that the actual scale factor at
 * the upsample step needn't be much less than one.)
 *
 * To provide the desired context, we have to retain the last two row groups
 * of one iMCU row while reading in the next iMCU row.  (The last row group
 * can't be processed until we have another row group for its below-context,
 * and so we have to save the next-to-last group too for its above-context.)
 * We could do this most simply by copying data around in our buffer, but
 * that'd be very slow.  We can avoid copying any data by creating a rather
 * strange pointer structure.  Here's how it works.  We allocate a workspace
 * consisting of M+2 row groups (where M = min_DCT_scaled_size is the number
 * of row groups per iMCU row).  We create two sets of redundant pointers to
 * the workspace.  Labeling the physical row groups 0 to M+1, the synthesized
 * pointer lists look like this:
 *                   M+1                          M-1
 * master pointer --> 0         master pointer --> 0
 *                    1                            1
 *                   ...                          ...
 *                   M-3                          M-3
 *                   M-2                           M
 *                   M-1                          M+1
 *                    M                           M-2
 *                   M+1                          M-1
 *                    0                            0
 * We read alternate iMCU rows using each master pointer; thus the last two
 * row groups of the previous iMCU row remain un-overwritten in the workspace.
 * The pointer lists are set up so that the required context rows appear to
 * be adjacent to the proper places when we pass the pointer lists to the
 * upsampler.
 *
 * The above pictures describe the normal state of the pointer lists.
 * At top and bottom of the image, we diddle the pointer lists to duplicate
 * the first or last sample row as necessary (this is cheaper than copying
 * sample rows around).
 *
 * This scheme breaks down if M < 2, ie, min_DCT_scaled_size is 1.  In that
 * situation each iMCU row provides only one row group so the buffering logic
 * must be different (eg, we must read two iMCU rows before we can emit the
 * first row group).  For now, we simply do not support providing context
 * rows when min_DCT_scaled_size is 1.  That combination seems unlikely to
 * be worth providing --- if someone wants a 1/8th-size preview, they probably
 * want it quick and dirty, so a context-free upsampler is sufficient.
 */


#if BITS_IN_JSAMPLE != 16 || defined(D_LOSSLESS_SUPPORTED)
LOCAL(void)
set_wraparound_pointers(j_decompress_ptr cinfo)
{
  my_main_ptr main_ptr = jdmainct_main(cinfo->main);
  int ci, i, rgroup;
  int M = cinfo->_min_DCT_scaled_size;
  jpeg_component_info *compptr;
  jdmainct_component_view components;
  jdmainct_row_view xbuf0, xbuf1;

  components = jdmainct_components(cinfo);
  for (ci = 0; ci < cinfo->num_components; ci++) {
    compptr = &components[ci];
    rgroup = (compptr->v_samp_factor * compptr->_DCT_scaled_size) /
      cinfo->_min_DCT_scaled_size;
    xbuf0 = jdmainct_xbuf_view(main_ptr, 0, ci, cinfo->num_components,
                               rgroup, M);
    xbuf1 = jdmainct_xbuf_view(main_ptr, 1, ci, cinfo->num_components,
                               rgroup, M);
    for (i = 0; i < rgroup; i++) {
      xbuf0[i] = xbuf0[rgroup * (M + 2) + i];
      xbuf1[i] = xbuf1[rgroup * (M + 2) + i];
      xbuf0[rgroup * (M + 3) + i] = xbuf0[i + rgroup];
      xbuf1[rgroup * (M + 3) + i] = xbuf1[i + rgroup];
    }
  }
}
#endif

/* Forward declarations */
METHODDEF(void) process_data_simple_main(j_decompress_ptr cinfo,
                                         _JSAMPARRAY output_buf,
                                         JDIMENSION *out_row_ctr,
                                         JDIMENSION out_rows_avail);
METHODDEF(void) process_data_context_main(j_decompress_ptr cinfo,
                                          _JSAMPARRAY output_buf,
                                          JDIMENSION *out_row_ctr,
                                          JDIMENSION out_rows_avail);
#ifdef QUANT_2PASS_SUPPORTED
METHODDEF(void) process_data_crank_post(j_decompress_ptr cinfo,
                                        _JSAMPARRAY output_buf,
                                        JDIMENSION *out_row_ctr,
                                        JDIMENSION out_rows_avail);
#endif


LOCAL(void)
alloc_funny_pointers(j_decompress_ptr cinfo)
/* Allocate space for the funny pointer lists.
 * This is done only once, not once per pass.
 */
{
  my_main_ptr main_ptr = jdmainct_main(cinfo->main);
  int ci, rgroup;
  int M = cinfo->_min_DCT_scaled_size;
  jpeg_component_info *compptr;
  _JSAMPARRAY xbuf;
  jdmainct_component_view components;
  jdmainct_image_view top;

  /* Get top-level space for component array pointers.
   * We alloc both arrays with one call to save a few cycles.
   */
  main_ptr->xbuffer[0] = jdmainct_simage_from_void
    ((*jdmainct_mem(cinfo)->alloc_small) (jdmainct_common(cinfo), JPOOL_IMAGE,
                           cinfo->num_components * 2 * sizeof(_JSAMPARRAY)),
     (size_t)cinfo->num_components * 2);
  top = jdmainct_images(main_ptr->xbuffer[0], (size_t)cinfo->num_components * 2);
  main_ptr->xbuffer[1] = jdmainct_image_at(top, (size_t)cinfo->num_components);
  components = jdmainct_components(cinfo);

  for (ci = 0; ci < cinfo->num_components; ci++) {
    compptr = &components[ci];
    rgroup = (compptr->v_samp_factor * compptr->_DCT_scaled_size) /
      cinfo->_min_DCT_scaled_size; /* height of a row group of component */
    /* Get space for pointer lists --- M+4 row groups in each list.
     * We alloc both pointer lists with one call to save a few cycles.
     */
    xbuf = jdmainct_sarray_from_void
      ((*jdmainct_mem(cinfo)->alloc_small) (jdmainct_common(cinfo), JPOOL_IMAGE,
                             2 * (rgroup * (M + 4)) * sizeof(_JSAMPROW)),
       (size_t)(2 * rgroup * (M + 4)));
    xbuf = jdmainct_offset_rows(xbuf, rgroup);
    jdmainct_xbuf_set(main_ptr, 0, ci, cinfo->num_components, xbuf);
    xbuf = jdmainct_offset_rows(xbuf, rgroup * (M + 4));
    jdmainct_xbuf_set(main_ptr, 1, ci, cinfo->num_components, xbuf);
  }
}


LOCAL(void)
make_funny_pointers(j_decompress_ptr cinfo)
/* Create the funny pointer lists discussed in the comments above.
 * The actual workspace is already allocated (in main_ptr->buffer),
 * and the space for the pointer lists is allocated too.
 * This routine just fills in the curiously ordered lists.
 * This will be repeated at the beginning of each pass.
 */
{
  my_main_ptr main_ptr = jdmainct_main(cinfo->main);
  int ci, i, rgroup;
  int M = cinfo->_min_DCT_scaled_size;
  jpeg_component_info *compptr;
  jdmainct_component_view components;
  jdmainct_image_view buffers;
  jdmainct_row_view buf, xbuf0, xbuf1;

  components = jdmainct_components(cinfo);
  buffers = jdmainct_images(main_ptr->buffer, (size_t)cinfo->num_components);
  for (ci = 0; ci < cinfo->num_components; ci++) {
    compptr = &components[ci];
    rgroup = (compptr->v_samp_factor * compptr->_DCT_scaled_size) /
      cinfo->_min_DCT_scaled_size; /* height of a row group of component */
    xbuf0 = jdmainct_xbuf_view(main_ptr, 0, ci, cinfo->num_components, rgroup, M);
    xbuf1 = jdmainct_xbuf_view(main_ptr, 1, ci, cinfo->num_components, rgroup, M);
    /* First copy the workspace pointers as-is */
    buf = jdmainct_rows(buffers[ci], (size_t)(rgroup * (M + 2)));
    for (i = 0; i < rgroup * (M + 2); i++) {
      xbuf0[i + rgroup] = buf[i];
      xbuf1[i + rgroup] = buf[i];
    }
    /* In the second list, put the last four row groups in swapped order */
    for (i = 0; i < rgroup * 2; i++) {
      xbuf1[rgroup * (M - 1) + i] = buf[rgroup * M + i];
      xbuf1[rgroup * (M + 1) + i] = buf[rgroup * (M - 2) + i];
    }
    /* The wraparound pointers at top and bottom will be filled later
     * (see set_wraparound_pointers, below).  Initially we want the "above"
     * pointers to duplicate the first actual data line.  This only needs
     * to happen in xbuffer[0].
    */
    for (i = 0; i < rgroup; i++) {
      xbuf0[i] = xbuf0[rgroup];
    }
  }
}


LOCAL(void)
set_bottom_pointers(j_decompress_ptr cinfo)
/* Change the pointer lists to duplicate the last sample row at the bottom
 * of the image.  whichptr indicates which xbuffer holds the final iMCU row.
 * Also sets rowgroups_avail to indicate number of nondummy row groups in row.
 */
{
  my_main_ptr main_ptr = jdmainct_main(cinfo->main);
  int ci, i, rgroup, iMCUheight, rows_left;
  jpeg_component_info *compptr;
  jdmainct_component_view components;
  jdmainct_row_view xbuf;
  int M = cinfo->_min_DCT_scaled_size;

  components = jdmainct_components(cinfo);
  for (ci = 0; ci < cinfo->num_components; ci++) {
    compptr = &components[ci];
    /* Count sample rows in one iMCU row and in one row group */
    iMCUheight = compptr->v_samp_factor * compptr->_DCT_scaled_size;
    rgroup = iMCUheight / cinfo->_min_DCT_scaled_size;
    /* Count nondummy sample rows remaining for this component */
    rows_left = (int)(compptr->downsampled_height % (JDIMENSION)iMCUheight);
    if (rows_left == 0) rows_left = iMCUheight;
    /* Count nondummy row groups.  Should get same answer for each component,
     * so we need only do it once.
     */
    if (ci == 0) {
      main_ptr->rowgroups_avail = (JDIMENSION)((rows_left - 1) / rgroup + 1);
    }
    /* Duplicate the last real sample row rgroup*2 times; this pads out the
     * last partial rowgroup and ensures at least one full rowgroup of context.
     */
    xbuf = jdmainct_xbuf_view(main_ptr, main_ptr->whichptr, ci,
                              cinfo->num_components, rgroup, M);
    for (i = 0; i < rgroup * 2; i++) {
      xbuf[rows_left + i + rgroup] = xbuf[rows_left - 1 + rgroup];
    }
  }
}


/*
 * Initialize for a processing pass.
 */

METHODDEF(void)
start_pass_main(j_decompress_ptr cinfo, J_BUF_MODE pass_mode)
{
  my_main_ptr main_ptr = jdmainct_main(cinfo->main);

  switch (pass_mode) {
  case JBUF_PASS_THRU:
    if (cinfo->upsample->need_context_rows) {
      main_ptr->pub._process_data = process_data_context_main;
      make_funny_pointers(cinfo); /* Create the xbuffer[] lists */
      main_ptr->whichptr = 0;   /* Read first iMCU row into xbuffer[0] */
      main_ptr->context_state = CTX_PREPARE_FOR_IMCU;
      main_ptr->iMCU_row_ctr = 0;
    } else {
      /* Simple case with no context needed */
      main_ptr->pub._process_data = process_data_simple_main;
    }
    main_ptr->buffer_full = FALSE;      /* Mark buffer empty */
    main_ptr->rowgroup_ctr = 0;
    break;
#ifdef QUANT_2PASS_SUPPORTED
  case JBUF_CRANK_DEST:
    /* For last pass of 2-pass quantization, just crank the postprocessor */
    main_ptr->pub._process_data = process_data_crank_post;
    break;
#endif
  default:
    ERREXIT(cinfo, JERR_BAD_BUFFER_MODE);
    break;
  }
}


/*
 * Process some data.
 * This handles the simple case where no context is required.
 */

METHODDEF(void)
process_data_simple_main(j_decompress_ptr cinfo, _JSAMPARRAY output_buf,
                         JDIMENSION *out_row_ctr, JDIMENSION out_rows_avail)
{
  my_main_ptr main_ptr = jdmainct_main(cinfo->main);
  JDIMENSION rowgroups_avail;

  /* Read input data if we haven't filled the main buffer yet */
  if (!main_ptr->buffer_full) {
    if (!(*cinfo->coef->_decompress_data) (cinfo, main_ptr->buffer))
      return;                   /* suspension forced, can do nothing more */
    main_ptr->buffer_full = TRUE;       /* OK, we have an iMCU row to work with */
  }

  /* There are always min_DCT_scaled_size row groups in an iMCU row. */
  rowgroups_avail = (JDIMENSION)cinfo->_min_DCT_scaled_size;
  /* Note: at the bottom of the image, we may pass extra garbage row groups
   * to the postprocessor.  The postprocessor has to check for bottom
   * of image anyway (at row resolution), so no point in us doing it too.
   */

  /* Feed the postprocessor */
  (*cinfo->post->_post_process_data) (cinfo, main_ptr->buffer,
                                      &main_ptr->rowgroup_ctr, rowgroups_avail,
                                      output_buf, out_row_ctr, out_rows_avail);

  /* Has postprocessor consumed all the data yet? If so, mark buffer empty */
  if (main_ptr->rowgroup_ctr >= rowgroups_avail) {
    main_ptr->buffer_full = FALSE;
    main_ptr->rowgroup_ctr = 0;
  }
}


/*
 * Process some data.
 * This handles the case where context rows must be provided.
 */

METHODDEF(void)
process_data_context_main(j_decompress_ptr cinfo, _JSAMPARRAY output_buf,
                          JDIMENSION *out_row_ctr, JDIMENSION out_rows_avail)
{
  my_main_ptr main_ptr = jdmainct_main(cinfo->main);

  /* Read input data if we haven't filled the main buffer yet */
  if (!main_ptr->buffer_full) {
    if (!(*cinfo->coef->_decompress_data) (cinfo,
                                           jdmainct_ximage(main_ptr, main_ptr->whichptr)))
      return;                   /* suspension forced, can do nothing more */
    main_ptr->buffer_full = TRUE;       /* OK, we have an iMCU row to work with */
    main_ptr->iMCU_row_ctr++;   /* count rows received */
  }

  /* Postprocessor typically will not swallow all the input data it is handed
   * in one call (due to filling the output buffer first).  Must be prepared
   * to exit and restart.  This switch lets us keep track of how far we got.
   * Note that each case falls through to the next on successful completion.
   */
  switch (main_ptr->context_state) {
  case CTX_POSTPONED_ROW:
    /* Call postprocessor using previously set pointers for postponed row */
    (*cinfo->post->_post_process_data) (cinfo,
                                        jdmainct_ximage(main_ptr, main_ptr->whichptr),
                                        &main_ptr->rowgroup_ctr,
                                        main_ptr->rowgroups_avail, output_buf,
                                        out_row_ctr, out_rows_avail);
    if (main_ptr->rowgroup_ctr < main_ptr->rowgroups_avail)
      return;                   /* Need to suspend */
    main_ptr->context_state = CTX_PREPARE_FOR_IMCU;
    if (*out_row_ctr >= out_rows_avail)
      return;                   /* Postprocessor exactly filled output buf */
    FALLTHROUGH                 /*FALLTHROUGH*/
  case CTX_PREPARE_FOR_IMCU:
    /* Prepare to process first M-1 row groups of this iMCU row */
    main_ptr->rowgroup_ctr = 0;
    main_ptr->rowgroups_avail = (JDIMENSION)(cinfo->_min_DCT_scaled_size - 1);
    /* Check for bottom of image: if so, tweak pointers to "duplicate"
     * the last sample row, and adjust rowgroups_avail to ignore padding rows.
     */
    if (main_ptr->iMCU_row_ctr == cinfo->total_iMCU_rows)
      set_bottom_pointers(cinfo);
    main_ptr->context_state = CTX_PROCESS_IMCU;
    FALLTHROUGH                 /*FALLTHROUGH*/
  case CTX_PROCESS_IMCU:
    /* Call postprocessor using previously set pointers */
    (*cinfo->post->_post_process_data) (cinfo,
                                        jdmainct_ximage(main_ptr, main_ptr->whichptr),
                                        &main_ptr->rowgroup_ctr,
                                        main_ptr->rowgroups_avail, output_buf,
                                        out_row_ctr, out_rows_avail);
    if (main_ptr->rowgroup_ctr < main_ptr->rowgroups_avail)
      return;                   /* Need to suspend */
    /* After the first iMCU, change wraparound pointers to normal state */
    if (main_ptr->iMCU_row_ctr == 1)
      set_wraparound_pointers(cinfo);
    /* Prepare to load new iMCU row using other xbuffer list */
    main_ptr->whichptr ^= 1;    /* 0=>1 or 1=>0 */
    main_ptr->buffer_full = FALSE;
    /* Still need to process last row group of this iMCU row, */
    /* which is saved at index M+1 of the other xbuffer */
    main_ptr->rowgroup_ctr = (JDIMENSION)(cinfo->_min_DCT_scaled_size + 1);
    main_ptr->rowgroups_avail = (JDIMENSION)(cinfo->_min_DCT_scaled_size + 2);
    main_ptr->context_state = CTX_POSTPONED_ROW;
  }
}


/*
 * Process some data.
 * Final pass of two-pass quantization: just call the postprocessor.
 * Source data will be the postprocessor controller's internal buffer.
 */

#ifdef QUANT_2PASS_SUPPORTED

METHODDEF(void)
process_data_crank_post(j_decompress_ptr cinfo, _JSAMPARRAY output_buf,
                        JDIMENSION *out_row_ctr, JDIMENSION out_rows_avail)
{
  (*cinfo->post->_post_process_data) (cinfo, (_JSAMPIMAGE)NULL,
                                      (JDIMENSION *)NULL, (JDIMENSION)0,
                                      output_buf, out_row_ctr, out_rows_avail);
}

#endif /* QUANT_2PASS_SUPPORTED */


/*
 * Initialize main buffer controller.
 */

GLOBAL(void)
_jinit_d_main_controller(j_decompress_ptr cinfo, boolean need_full_buffer)
{
  my_main_ptr main_ptr;
  int ci, rgroup, ngroups;
  jpeg_component_info *compptr;
  jdmainct_component_view components;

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

  main_ptr = jdmainct_main_from_void
    ((*jdmainct_mem(cinfo)->alloc_small) (jdmainct_common(cinfo), JPOOL_IMAGE,
                                           sizeof(my_main_controller)));
  memset(main_ptr, 0, sizeof(my_main_controller));
  cinfo->main = &main_ptr->pub;
  main_ptr->pub.start_pass = start_pass_main;

  if (need_full_buffer)         /* shouldn't happen */
    ERREXIT(cinfo, JERR_BAD_BUFFER_MODE);

  /* Allocate the workspace.
   * ngroups is the number of row groups we need.
   */
  if (cinfo->upsample->need_context_rows) {
    if (cinfo->_min_DCT_scaled_size < 2) /* unsupported, see comments above */
      ERREXIT(cinfo, JERR_NOTIMPL);
    alloc_funny_pointers(cinfo); /* Alloc space for xbuffer[] lists */
    ngroups = cinfo->_min_DCT_scaled_size + 2;
  } else {
    ngroups = cinfo->_min_DCT_scaled_size;
  }

  components = jdmainct_components(cinfo);
  for (ci = 0; ci < cinfo->num_components; ci++) {
    compptr = &components[ci];
    rgroup = (compptr->v_samp_factor * compptr->_DCT_scaled_size) /
      cinfo->_min_DCT_scaled_size; /* height of a row group of component */
    main_ptr->buffer[ci] = jdmainct_sarray_from_sarray
      ((*jdmainct_mem(cinfo)->alloc_sarray)
       (jdmainct_common(cinfo), JPOOL_IMAGE,
        compptr->width_in_blocks * compptr->_DCT_scaled_size,
        (JDIMENSION)(rgroup * ngroups)), (size_t)(rgroup * ngroups));
  }
}

#endif /* BITS_IN_JSAMPLE != 16 || defined(D_LOSSLESS_SUPPORTED) */
