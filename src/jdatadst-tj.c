/*
 * jdatadst-tj.c
 *
 * This file was part of the Independent JPEG Group's software:
 * Copyright (C) 1994-1996, Thomas G. Lane.
 * Modified 2009-2012 by Guido Vollbeding.
 * libjpeg-turbo Modifications:
 * Copyright (C) 2011, 2014, 2016, 2019, 2022-2023, 2025-2026, D. R. Commander.
 * For conditions of distribution and use, see the accompanying README.ijg
 * file.
 *
 * This file contains compression data destination routines for the case of
 * emitting JPEG data to memory or to a file (or any stdio stream).
 * While these routines are sufficient for most applications,
 * some will want to use a different destination manager.
 * IMPORTANT: we assume that fwrite() will correctly transcribe an array of
 * JOCTETs into 8-bit-wide elements on external storage.  If char is wider
 * than 8 bits on your machine, you may need to do some tweaking.
 */

/* this is not a core library module, so it doesn't define JPEG_INTERNALS */
#define JPEG_INTERNALS
#include "jinclude.h"
#include "jpeglib.h"
#include "jerror.h"
#if !defined(_MSC_VER) || _MSC_VER > 1600
#include <stdint.h>
#endif

void jpeg_mem_dest_tj(j_compress_ptr cinfo,
                      unsigned char *J_NULLABLE *outbuffer,
                      size_t *outsize, boolean alloc);


#define OUTPUT_BUF_SIZE  4096   /* choose an efficiently fwrite'able size */


/* Expanded data destination object for memory output */

typedef struct {
  struct jpeg_destination_mgr pub; /* public fields */

  unsigned char *J_NULLABLE *outbuffer; /* target buffer */
  size_t *outsize;
  unsigned char *J_NULLABLE newbuffer; /* newly allocated buffer */
  JOCTET *J_NULLABLE buffer;    /* start of buffer */
  size_t bufsize;
  boolean alloc;
} my_mem_destination_mgr;

typedef my_mem_destination_mgr *my_mem_dest_ptr;

/* Keep the private/public structure and allocator cast boundaries in small
 * helpers.  The allocator returns storage with no typed pointer provenance. */
J_UNSAFE static INLINE j_common_ptr
jdatadst_tj_common(j_compress_ptr cinfo)
{
  return (j_common_ptr)cinfo;
}

J_UNSAFE static INLINE my_mem_dest_ptr
jdatadst_tj_dest(struct jpeg_destination_mgr *p)
{
  return (my_mem_dest_ptr)p;
}

J_UNSAFE static INLINE struct jpeg_destination_mgr *
jdatadst_tj_dest_pub(void *p)
{
  return (struct jpeg_destination_mgr *)p;
}

J_UNSAFE static INLINE JOCTET *
jdatadst_tj_bytes(void *p)
{
  return (JOCTET *)p;
}

J_UNSAFE static INLINE JOCTET *J_NULLABLE
jdatadst_tj_malloc_bytes(void *J_NULLABLE p)
{
  return (JOCTET *)p;
}

static INLINE struct jpeg_memory_mgr *
jdatadst_tj_mem(j_compress_ptr cinfo)
{
  if (cinfo->mem == NULL)
    J_SAFE_ABORT();
  return cinfo->mem;
}

/* Advance a newly allocated output cursor within its allocation. */
J_UNSAFE static INLINE JOCTET *
jdatadst_tj_advance(JOCTET *p, size_t offset, size_t count)
{
#ifdef __SAFE_C__
  JOCTET * __bidi_indexable view;
#else
  JOCTET *view;
#endif
  view = J_FORGE_BYTES(JOCTET *, p, count);
  p = J_FORGE_SINGLE(JOCTET *, view + offset);
  return p;
}

#undef ERREXIT
#define ERREXIT(cinfo, code) \
  ((cinfo)->err->msg_code = (code), \
   (*(cinfo)->err->error_exit) (jdatadst_tj_common(cinfo)))
#undef ERREXIT1
#define ERREXIT1(cinfo, code, p1) \
  ((cinfo)->err->msg_code = (code), \
   (cinfo)->err->msg_parm.i[0] = (p1), \
   (*(cinfo)->err->error_exit) (jdatadst_tj_common(cinfo)))


/*
 * Initialize destination --- called by jpeg_start_compress
 * before any data is actually written.
 */

METHODDEF(void)
init_mem_destination(j_compress_ptr cinfo)
{
  /* no work necessary here */
}


/*
 * Empty the output buffer --- called whenever buffer fills up.
 *
 * In typical applications, this should write the entire output buffer
 * (ignoring the current state of next_output_byte & free_in_buffer),
 * reset the pointer & count to the start of the buffer, and return TRUE
 * indicating that the buffer has been dumped.
 *
 * In applications that need to be able to suspend compression due to output
 * overrun, a FALSE return indicates that the buffer cannot be emptied now.
 * In this situation, the compressor will return to its caller (possibly with
 * an indication that it has not accepted all the supplied scanlines).  The
 * application should resume compression after it has made more room in the
 * output buffer.  Note that there are substantial restrictions on the use of
 * suspension --- see the documentation.
 *
 * When suspending, the compressor will back up to a convenient restart point
 * (typically the start of the current MCU). next_output_byte & free_in_buffer
 * indicate where the restart point will be if the current call returns FALSE.
 * Data beyond this point will be regenerated after resumption, so do not
 * write it out when emptying the buffer externally.
 */

METHODDEF(boolean)
empty_mem_output_buffer(j_compress_ptr cinfo)
{
  size_t nextsize;
#ifdef __SAFE_C__
  JOCTET * __bidi_indexable next_view;
  JOCTET * __bidi_indexable old_view;
#else
  JOCTET *next_view;
  JOCTET *old_view;
#endif
  JOCTET *nextbuffer;
  my_mem_dest_ptr dest;

  if (cinfo->dest == NULL)
    J_SAFE_ABORT();
  dest = jdatadst_tj_dest(cinfo->dest);
  if (dest->buffer == NULL)
    J_SAFE_ABORT();

  if (!dest->alloc) ERREXIT(cinfo, JERR_BUFFER_SIZE);

  /* Try to allocate new buffer with double size
   *
   * NOTE: The following check isn't actually necessary.  On 64-bit systems,
   * the maximum theoretical JPEG size is
   * 65500 * 65500 * cinfo->num_components * sizeof(DCTELEM) bytes, which is of
   * course much less than 8 exabytes (SIZE_MAX / 2).  On 32-bit systems,
   * malloc() will never return a buffer >= 2 GB, so the malloc() call will
   * fail before 32-bit integer overflow/wraparound can occur.  The sole
   * purpose of this code is to shut up automated code analysis tools.
   */
  if (dest->bufsize > SIZE_MAX / 2)
    ERREXIT1(cinfo, JERR_OUT_OF_MEMORY, 13);
  nextsize = dest->bufsize * 2;
  nextbuffer = jdatadst_tj_malloc_bytes(MALLOC(nextsize));

  if (nextbuffer == NULL) {
    ERREXIT1(cinfo, JERR_OUT_OF_MEMORY, 12);
    return FALSE;
  }

  J_UNSAFE_BEGIN
  next_view = J_FORGE_BYTES(JOCTET *, nextbuffer, nextsize);
  old_view = J_FORGE_BYTES(JOCTET *, dest->buffer, dest->bufsize);
  J_UNSAFE_END;
  memcpy(next_view, old_view, dest->bufsize);

  free(dest->newbuffer);

  dest->newbuffer = nextbuffer;

  dest->pub.next_output_byte = jdatadst_tj_advance(nextbuffer, dest->bufsize,
                                                   nextsize);
  dest->pub.free_in_buffer = dest->bufsize;

  dest->buffer = nextbuffer;
  dest->bufsize = nextsize;

  return TRUE;
}


/*
 * Terminate destination --- called by jpeg_finish_compress
 * after all data has been written.  Usually needs to flush buffer.
 *
 * NB: *not* called by jpeg_abort or jpeg_destroy; surrounding
 * application must deal with any cleanup that should happen even
 * for error exit.
 *
 * VERY IMPORTANT: If empty_mem_output_buffer() reallocates the output buffer,
 * then the application's copy of the buffer pointer will not be updated until
 * term_mem_destination() is called.  If the application provides its own error
 * handler, then it must ensure that jpeg_finish_compress() has completed, or
 * it must manually call the destination manager's term_destination() method,
 * before freeing the output buffer.
 */

METHODDEF(void)
term_mem_destination(j_compress_ptr cinfo)
{
  my_mem_dest_ptr dest;

  if (cinfo->dest == NULL)
    J_SAFE_ABORT();
  dest = jdatadst_tj_dest(cinfo->dest);

  if (dest->alloc) *dest->outbuffer = dest->buffer;
  *dest->outsize = dest->bufsize - dest->pub.free_in_buffer;
}


/*
 * Prepare for output to a memory buffer.
 * The caller may supply an own initial buffer with appropriate size.
 * Otherwise, or when the actual data output exceeds the given size,
 * the library adapts the buffer size as necessary.
 * The standard library functions malloc/free are used for allocating
 * larger memory, so the buffer is available to the application after
 * finishing compression, and then the application is responsible for
 * freeing the requested memory.
 */

GLOBAL(void)
jpeg_mem_dest_tj(j_compress_ptr cinfo,
                 unsigned char *J_NULLABLE *outbuffer,
                 size_t *outsize, boolean alloc)
{
  boolean reused = FALSE;
  my_mem_dest_ptr dest;

  if (outbuffer == NULL || outsize == NULL)     /* sanity check */
    ERREXIT(cinfo, JERR_BUFFER_SIZE);

  /* The destination object is made permanent so that multiple JPEG images
   * can be written to the same buffer without re-executing jpeg_mem_dest.
   */
  if (cinfo->dest == NULL) {    /* first time for this JPEG object? */
    cinfo->dest = jdatadst_tj_dest_pub
      ((*jdatadst_tj_mem(cinfo)->alloc_small) (jdatadst_tj_common(cinfo),
                                               JPOOL_PERMANENT,
                                               sizeof(my_mem_destination_mgr)));
    if (cinfo->dest == NULL)
      J_SAFE_ABORT();
    dest = jdatadst_tj_dest(cinfo->dest);
    dest->newbuffer = NULL;
    dest->buffer = NULL;
  } else if (cinfo->dest->init_destination != init_mem_destination) {
    /* It is unsafe to reuse the existing destination manager unless it was
     * created by this function.
     */
    ERREXIT(cinfo, JERR_BUFFER_SIZE);
  }

  if (cinfo->dest == NULL)
    J_SAFE_ABORT();
  dest = jdatadst_tj_dest(cinfo->dest);
  dest->pub.init_destination = init_mem_destination;
  dest->pub.empty_output_buffer = empty_mem_output_buffer;
  dest->pub.term_destination = term_mem_destination;
  if (dest->buffer == *outbuffer && *outbuffer != NULL && alloc && dest->alloc)
    reused = TRUE;
  dest->outbuffer = outbuffer;
  dest->outsize = outsize;
  dest->alloc = alloc;

  if (*outbuffer == NULL || (*outsize == 0 && !reused)) {
    if (alloc) {
      /* Allocate initial buffer */
      dest->newbuffer = *outbuffer =
        jdatadst_tj_malloc_bytes(MALLOC(OUTPUT_BUF_SIZE));
      if (dest->newbuffer == NULL) {
        ERREXIT1(cinfo, JERR_OUT_OF_MEMORY, 10);
        return;
      }
      *outsize = OUTPUT_BUF_SIZE;
    } else
      ERREXIT(cinfo, JERR_BUFFER_SIZE);
  } else
    dest->newbuffer = *outbuffer;

  if (*outbuffer == NULL)
    J_SAFE_ABORT();
  dest->buffer = *outbuffer;
  dest->pub.next_output_byte = *outbuffer;
  if (!reused)
    dest->bufsize = *outsize;
  dest->pub.free_in_buffer = dest->bufsize;
}
