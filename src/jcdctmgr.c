/*
 * jcdctmgr.c
 *
 * This file was part of the Independent JPEG Group's software:
 * Copyright (C) 1994-1996, Thomas G. Lane.
 * libjpeg-turbo Modifications:
 * Copyright (C) 1999-2006, MIYASAKA Masaru.
 * Copyright 2009 Pierre Ossman <ossman@cendio.se> for Cendio AB
 * Copyright (C) 2011, 2014-2015, 2022, 2024-2026, D. R. Commander.
 * For conditions of distribution and use, see the accompanying README.ijg
 * file.
 *
 * This file contains the forward-DCT management logic.
 * This code selects a particular DCT implementation to be used,
 * and it performs related housekeeping chores including coefficient
 * quantization.
 */

#define JPEG_INTERNALS
#include "jinclude.h"
#include "jpeglib.h"
#include "jdct.h"               /* Private declarations for DCT subsystem */
#if J_SIMD_ENABLED
#include "../simd/jsimddct.h"
#endif
#ifdef WITH_PROFILE
#include "tjutil.h"
#endif


#if defined(DCT_ISLOW_SUPPORTED) || defined(DCT_IFAST_SUPPORTED) || \
    defined(DCT_FLOAT_SUPPORTED)

#ifdef __SAFE_C__
typedef DCTELEM * __bidi_indexable jcdctmgr_dtbl_view;
typedef _JSAMPROW * __bidi_indexable jcdctmgr_array_view;
typedef _JSAMPLE * __bidi_indexable jcdctmgr_row_view;
typedef JBLOCK * __bidi_indexable jcdctmgr_block_view;
typedef JCOEF * __bidi_indexable jcdctmgr_coef_view;
typedef jpeg_component_info * __bidi_indexable jcdctmgr_component_view;
#ifdef DCT_FLOAT_SUPPORTED
typedef FAST_FLOAT * __bidi_indexable jcdctmgr_fdtbl_view;
#endif
#else
typedef DCTELEM *jcdctmgr_dtbl_view;
typedef _JSAMPROW *jcdctmgr_array_view;
typedef _JSAMPLE *jcdctmgr_row_view;
typedef JBLOCK *jcdctmgr_block_view;
typedef JCOEF *jcdctmgr_coef_view;
typedef jpeg_component_info *jcdctmgr_component_view;
#ifdef DCT_FLOAT_SUPPORTED
typedef FAST_FLOAT *jcdctmgr_fdtbl_view;
#endif
#endif

/* The common record is the ABI prefix of jpeg_compress_struct. */
J_UNSAFE static INLINE j_common_ptr
jcdctmgr_common(j_compress_ptr cinfo)
{
  return (j_common_ptr)cinfo;
}

/* Forge an allocated divisor/workspace array at its allocation boundary. */
J_UNSAFE static INLINE jcdctmgr_dtbl_view
jcdctmgr_dtbl_from_void(void *p, size_t count)
{
#ifdef __SAFE_C__
  void * __bidi_indexable view;
#else
  void *view;
#endif
  view = J_FORGE_BYTES(void *, p, count * sizeof(DCTELEM));
  return (jcdctmgr_dtbl_view)view;
}

J_UNSAFE static INLINE jcdctmgr_dtbl_view
jcdctmgr_dtbl(DCTELEM *p, size_t count)
{
  return J_FORGE_BIDI(DCTELEM *, p, count);
}

#ifdef DCT_FLOAT_SUPPORTED
J_UNSAFE static INLINE jcdctmgr_fdtbl_view
jcdctmgr_fdtbl_from_void(void *p, size_t count)
{
#ifdef __SAFE_C__
  void * __bidi_indexable view;
#else
  void *view;
#endif
  view = J_FORGE_BYTES(void *, p, count * sizeof(FAST_FLOAT));
  return (jcdctmgr_fdtbl_view)view;
}

J_UNSAFE static INLINE jcdctmgr_fdtbl_view
jcdctmgr_fdtbl(FAST_FLOAT *p, size_t count)
{
  return J_FORGE_BIDI(FAST_FLOAT *, p, count);
}
#endif

/* Forge caller-provided sample rows and coefficient blocks at use sites. */
J_UNSAFE static INLINE jcdctmgr_array_view
jcdctmgr_rows(_JSAMPARRAY p, size_t count)
{
  return J_FORGE_BIDI(_JSAMPROW *, p, count);
}

J_UNSAFE static INLINE jcdctmgr_row_view
jcdctmgr_row(_JSAMPROW p, size_t count)
{
  return J_FORGE_BIDI(_JSAMPLE *, p, count);
}

J_UNSAFE static INLINE jcdctmgr_block_view
jcdctmgr_blocks(JBLOCKROW p, size_t count)
{
  return J_FORGE_BIDI(JBLOCK *, p, count);
}

J_UNSAFE static INLINE jcdctmgr_coef_view
jcdctmgr_coefs(JCOEFPTR p, size_t count)
{
  return J_FORGE_BIDI(JCOEF *, p, count);
}

#undef ERREXIT
#define ERREXIT(cinfo, code) \
  ((cinfo)->err->msg_code = (code), \
   (*(cinfo)->err->error_exit) (jcdctmgr_common(cinfo)))
#undef ERREXIT1
#define ERREXIT1(cinfo, code, p1) \
  ((cinfo)->err->msg_code = (code), \
   (cinfo)->err->msg_parm.i[0] = (p1), \
   (*(cinfo)->err->error_exit) (jcdctmgr_common(cinfo)))


/* Private subobject for this module */

METHODDEF(void) quantize(JCOEFPTR, DCTELEM *, DCTELEM *);

typedef struct {
  struct jpeg_forward_dct pub;  /* public fields */

  /* Pointer to the DCT routine actually in use */
  forward_DCT_method_ptr dct;
  convsamp_method_ptr convsamp;
  quantize_method_ptr quantize;

  /* The actual post-DCT divisors --- not identical to the quant table
   * entries, because of scaling (especially for an unnormalized DCT).
   * Each table is given in normal array order.
   */
  jcdctmgr_dtbl_view J_NULLABLE divisors[NUM_QUANT_TBLS];

  /* work area for FDCT subroutine */
  jcdctmgr_dtbl_view workspace;

#ifdef DCT_FLOAT_SUPPORTED
  /* Same as above for the floating-point case. */
  float_DCT_method_ptr float_dct;
  float_convsamp_method_ptr float_convsamp;
  float_quantize_method_ptr float_quantize;
  jcdctmgr_fdtbl_view J_NULLABLE float_divisors[NUM_QUANT_TBLS];
  jcdctmgr_fdtbl_view float_workspace;
#endif
} my_fdct_controller;

typedef my_fdct_controller *my_fdct_ptr;

/* Private and public FDCT controllers share an ABI prefix. */
J_UNSAFE static INLINE my_fdct_ptr
jcdctmgr_fdct(struct jpeg_forward_dct *p)
{
  return (my_fdct_ptr)p;
}

/* alloc_small returned one private FDCT controller. */
J_UNSAFE static INLINE my_fdct_ptr
jcdctmgr_fdct_from_void(void *p)
{
  return (my_fdct_ptr)p;
}


#if BITS_IN_JSAMPLE == 8

/*
 * Find the highest bit in an integer through binary search.
 */

LOCAL(int)
flss(UINT16 val)
{
  int bit;

  bit = 16;

  if (!val)
    return 0;

  if (!(val & 0xff00)) {
    bit -= 8;
    val <<= 8;
  }
  if (!(val & 0xf000)) {
    bit -= 4;
    val <<= 4;
  }
  if (!(val & 0xc000)) {
    bit -= 2;
    val <<= 2;
  }
  if (!(val & 0x8000)) {
    bit -= 1;
    val <<= 1;
  }

  return bit;
}


/*
 * Compute values to do a division using reciprocal.
 *
 * This implementation is based on an algorithm described in
 *   "Optimizing subroutines in assembly language:
 *   An optimization guide for x86 platforms" (https://agner.org/optimize).
 * More information about the basic algorithm can be found in
 * the paper "Integer Division Using Reciprocals" by Robert Alverson.
 *
 * The basic idea is to replace x/d by x * d^-1. In order to store
 * d^-1 with enough precision we shift it left a few places. It turns
 * out that this algoright gives just enough precision, and also fits
 * into DCTELEM:
 *
 *   b = (the number of significant bits in divisor) - 1
 *   r = (word size) + b
 *   f = 2^r / divisor
 *
 * f will not be an integer for most cases, so we need to compensate
 * for the rounding error introduced:
 *
 *   no fractional part:
 *
 *       result = input >> r
 *
 *   fractional part of f < 0.5:
 *
 *       round f down to nearest integer
 *       result = ((input + 1) * f) >> r
 *
 *   fractional part of f > 0.5:
 *
 *       round f up to nearest integer
 *       result = (input * f) >> r
 *
 * This is the original algorithm that gives truncated results. But we
 * want properly rounded results, so we replace "input" with
 * "input + divisor/2".
 *
 * In order to allow SIMD implementations we also tweak the values to
 * allow the same calculation to be made at all times:
 *
 *   dctbl[0] = f rounded to nearest integer
 *   dctbl[1] = divisor / 2 (+ 1 if fractional part of f < 0.5)
 *   dctbl[2] = 1 << ((word size) * 2 - r)
 *   dctbl[3] = r - (word size)
 *
 * dctbl[2] is for stupid instruction sets where the shift operation
 * isn't member wise (e.g. MMX).
 *
 * The reason dctbl[2] and dctbl[3] reduce the shift with (word size)
 * is that most SIMD implementations have a "multiply and store top
 * half" operation.
 *
 * Lastly, we store each of the values in their own table instead
 * of in a consecutive manner, yet again in order to allow SIMD
 * routines.
 */

LOCAL(int)
compute_reciprocal(UINT16 divisor, jcdctmgr_dtbl_view dtbl)
{
  UDCTELEM2 fq, fr;
  UDCTELEM c;
  int b, r;

  if (divisor <= 1) {
    /* divisor == 1 means unquantized, so these reciprocal/correction/shift
     * values will cause the C quantization algorithm to act like the
     * identity function.  Since only the C quantization algorithm is used in
     * these cases, the scale value is irrelevant.
     *
     * divisor == 0 can never happen in a normal program, because
     * jpeg_add_quant_table() clamps values < 1.  However, a program could
     * abuse the API by manually modifying the exposed quantization table just
     * before calling jpeg_start_compress().  Thus, we effectively clamp
     * values < 1 here as well, to avoid dividing by 0.
     */
    dtbl[DCTSIZE2 * 0] = (DCTELEM)1;                        /* reciprocal */
    dtbl[DCTSIZE2 * 1] = (DCTELEM)0;                        /* correction */
    dtbl[DCTSIZE2 * 2] = (DCTELEM)1;                        /* scale */
    dtbl[DCTSIZE2 * 3] = -(DCTELEM)(sizeof(DCTELEM) * 8);   /* shift */
    return 0;
  }

  b = flss(divisor) - 1;
  r  = sizeof(DCTELEM) * 8 + b;

  fq = ((UDCTELEM2)1 << r) / divisor;
  fr = ((UDCTELEM2)1 << r) % divisor;

  c = divisor / 2;                      /* for rounding */

  if (fr == 0) {                        /* divisor is power of two */
    /* fq will be one bit too large to fit in DCTELEM, so adjust */
    fq >>= 1;
    r--;
  } else if (fr <= (divisor / 2U)) {    /* fractional part is < 0.5 */
    c++;
  } else {                              /* fractional part is > 0.5 */
    fq++;
  }

  dtbl[DCTSIZE2 * 0] = (DCTELEM)fq;     /* reciprocal */
  dtbl[DCTSIZE2 * 1] = (DCTELEM)c;      /* correction + roundfactor */
#if J_SIMD_ENABLED
  dtbl[DCTSIZE2 * 2] = (DCTELEM)(1 << (sizeof(DCTELEM) * 8 * 2 - r)); /* scale */
#else
  dtbl[DCTSIZE2 * 2] = 1;
#endif
  dtbl[DCTSIZE2 * 3] = (DCTELEM)r - sizeof(DCTELEM) * 8; /* shift */

  if (r <= 16) return 0;
  else return 1;
}

#endif


/*
 * Initialize for a processing pass.
 * Verify that all referenced Q-tables are present, and set up
 * the divisor table for each one.
 * In the current implementation, DCT of all components is done during
 * the first pass, even if only some components will be output in the
 * first scan.  Hence all components should be examined here.
 */

METHODDEF(void)
start_pass_fdctmgr(j_compress_ptr cinfo)
{
  my_fdct_ptr fdct = jcdctmgr_fdct(cinfo->fdct);
  int ci, qtblno, i;
  jpeg_component_info *compptr;
  JQUANT_TBL *qtbl;
  jcdctmgr_dtbl_view dtbl;
  jcdctmgr_component_view components;

  if (cinfo->mem == NULL || cinfo->comp_info == NULL)
    J_SAFE_ABORT();
  J_UNSAFE_BEGIN
  components = J_FORGE_BIDI(jpeg_component_info *, cinfo->comp_info,
                            (size_t)cinfo->num_components);
  J_UNSAFE_END;
  for (ci = 0; ci < cinfo->num_components; ci++) {
    compptr = &components[ci];
    qtblno = compptr->quant_tbl_no;
    /* Make sure specified quantization table is present */
    if (qtblno < 0 || qtblno >= NUM_QUANT_TBLS ||
        cinfo->quant_tbl_ptrs[qtblno] == NULL)
      ERREXIT1(cinfo, JERR_NO_QUANT_TABLE, qtblno);
    qtbl = cinfo->quant_tbl_ptrs[qtblno];
    if (qtbl == NULL) {
      ERREXIT1(cinfo, JERR_NO_QUANT_TABLE, qtblno);
      J_SAFE_ABORT();
    }
    /* Compute divisors for this quant table */
    /* We may do this more than once for same table, but it's not a big deal */
    switch (cinfo->dct_method) {
#ifdef DCT_ISLOW_SUPPORTED
    case JDCT_ISLOW:
      /* For LL&M IDCT method, divisors are equal to raw quantization
       * coefficients multiplied by 8 (to counteract scaling).
       */
      if (fdct->divisors[qtblno] == NULL) {
        fdct->divisors[qtblno] = jcdctmgr_dtbl_from_void
          ((*cinfo->mem->alloc_small) (jcdctmgr_common(cinfo), JPOOL_IMAGE,
                                       (DCTSIZE2 * 4) * sizeof(DCTELEM)),
           DCTSIZE2 * 4);
      }
      dtbl = fdct->divisors[qtblno];
      if (dtbl == NULL)
        J_SAFE_ABORT();
      for (i = 0; i < DCTSIZE2; i++) {
#if BITS_IN_JSAMPLE == 8
#if J_SIMD_ENABLED
        if (!compute_reciprocal(qtbl->quantval[i] << 3, dtbl + i) &&
            fdct->quantize != quantize)
          fdct->quantize = quantize;
#else
        compute_reciprocal(qtbl->quantval[i] << 3, dtbl + i);
#endif
#else
        dtbl[i] = ((DCTELEM)qtbl->quantval[i]) << 3;
#endif
      }
      break;
#endif
#ifdef DCT_IFAST_SUPPORTED
    case JDCT_IFAST:
      {
        /* For AA&N IDCT method, divisors are equal to quantization
         * coefficients scaled by scalefactor[row]*scalefactor[col], where
         *   scalefactor[0] = 1
         *   scalefactor[k] = cos(k*PI/16) * sqrt(2)    for k=1..7
         * We apply a further scale factor of 8.
         */
#define CONST_BITS  14
        static const INT16 aanscales[DCTSIZE2] = {
          /* precomputed values scaled up by 14 bits */
          16384, 22725, 21407, 19266, 16384, 12873,  8867,  4520,
          22725, 31521, 29692, 26722, 22725, 17855, 12299,  6270,
          21407, 29692, 27969, 25172, 21407, 16819, 11585,  5906,
          19266, 26722, 25172, 22654, 19266, 15137, 10426,  5315,
          16384, 22725, 21407, 19266, 16384, 12873,  8867,  4520,
          12873, 17855, 16819, 15137, 12873, 10114,  6967,  3552,
           8867, 12299, 11585, 10426,  8867,  6967,  4799,  2446,
           4520,  6270,  5906,  5315,  4520,  3552,  2446,  1247
        };
        SHIFT_TEMPS

        if (fdct->divisors[qtblno] == NULL) {
          fdct->divisors[qtblno] = jcdctmgr_dtbl_from_void
            ((*cinfo->mem->alloc_small) (jcdctmgr_common(cinfo), JPOOL_IMAGE,
                                         (DCTSIZE2 * 4) * sizeof(DCTELEM)),
             DCTSIZE2 * 4);
        }
        dtbl = fdct->divisors[qtblno];
        if (dtbl == NULL)
          J_SAFE_ABORT();
        for (i = 0; i < DCTSIZE2; i++) {
#if BITS_IN_JSAMPLE == 8
#if J_SIMD_ENABLED
          if (!compute_reciprocal(
                DESCALE(MULTIPLY16V16((JLONG)qtbl->quantval[i],
                                      (JLONG)aanscales[i]),
                        CONST_BITS - 3), dtbl + i) &&
              fdct->quantize != quantize)
            fdct->quantize = quantize;
#else
          compute_reciprocal(
            DESCALE(MULTIPLY16V16((JLONG)qtbl->quantval[i],
                                  (JLONG)aanscales[i]),
                    CONST_BITS-3), dtbl + i);
#endif
#else
          dtbl[i] = (DCTELEM)
            DESCALE(MULTIPLY16V16((JLONG)qtbl->quantval[i],
                                  (JLONG)aanscales[i]),
                    CONST_BITS - 3);
#endif
        }
      }
      break;
#endif
#ifdef DCT_FLOAT_SUPPORTED
    case JDCT_FLOAT:
      {
        /* For float AA&N IDCT method, divisors are equal to quantization
         * coefficients scaled by scalefactor[row]*scalefactor[col], where
         *   scalefactor[0] = 1
         *   scalefactor[k] = cos(k*PI/16) * sqrt(2)    for k=1..7
         * We apply a further scale factor of 8.
         * What's actually stored is 1/divisor so that the inner loop can
         * use a multiplication rather than a division.
         */
        jcdctmgr_fdtbl_view fdtbl;
        int row, col;
        static const double aanscalefactor[DCTSIZE] = {
          1.0, 1.387039845, 1.306562965, 1.175875602,
          1.0, 0.785694958, 0.541196100, 0.275899379
        };

        if (fdct->float_divisors[qtblno] == NULL) {
          fdct->float_divisors[qtblno] = jcdctmgr_fdtbl_from_void
            ((*cinfo->mem->alloc_small) (jcdctmgr_common(cinfo), JPOOL_IMAGE,
                                         DCTSIZE2 * sizeof(FAST_FLOAT)),
             DCTSIZE2);
        }
        fdtbl = fdct->float_divisors[qtblno];
        if (fdtbl == NULL)
          J_SAFE_ABORT();
        i = 0;
        for (row = 0; row < DCTSIZE; row++) {
          for (col = 0; col < DCTSIZE; col++) {
            fdtbl[i] = (FAST_FLOAT)
              (1.0 / (((double)qtbl->quantval[i] *
                       aanscalefactor[row] * aanscalefactor[col] * 8.0)));
            i++;
          }
        }
      }
      break;
#endif
    default:
      ERREXIT(cinfo, JERR_NOT_COMPILED);
      break;
    }
  }
}


/*
 * Load data into workspace, applying unsigned->signed conversion.
 */

METHODDEF(void)
convsamp(_JSAMPARRAY sample_data, JDIMENSION start_col, DCTELEM *workspace)
{
  register jcdctmgr_dtbl_view workspaceptr;
  register jcdctmgr_row_view elemptr;
  register int elemr;
  jcdctmgr_array_view samples;
  jcdctmgr_dtbl_view workspace_view;

  if (sample_data == NULL || workspace == NULL)
    J_SAFE_ABORT();
  samples = jcdctmgr_rows(sample_data, DCTSIZE);
  workspace_view = jcdctmgr_dtbl(workspace, DCTSIZE2);
  workspaceptr = workspace_view;
  for (elemr = 0; elemr < DCTSIZE; elemr++) {
    elemptr = jcdctmgr_row(samples[elemr],
                           (size_t)(start_col + DCTSIZE)) + start_col;

#if DCTSIZE == 8                /* unroll the inner loop */
    *workspaceptr++ = (*elemptr++) - _CENTERJSAMPLE;
    *workspaceptr++ = (*elemptr++) - _CENTERJSAMPLE;
    *workspaceptr++ = (*elemptr++) - _CENTERJSAMPLE;
    *workspaceptr++ = (*elemptr++) - _CENTERJSAMPLE;
    *workspaceptr++ = (*elemptr++) - _CENTERJSAMPLE;
    *workspaceptr++ = (*elemptr++) - _CENTERJSAMPLE;
    *workspaceptr++ = (*elemptr++) - _CENTERJSAMPLE;
    *workspaceptr++ = (*elemptr++) - _CENTERJSAMPLE;
#else
    {
      register int elemc;
      for (elemc = DCTSIZE; elemc > 0; elemc--)
        *workspaceptr++ = (*elemptr++) - _CENTERJSAMPLE;
    }
#endif
  }
}


/*
 * Quantize/descale the coefficients, and store into coef_blocks[].
 */

METHODDEF(void)
quantize(JCOEFPTR coef_block, DCTELEM *divisors, DCTELEM *workspace)
{
  int i;
  DCTELEM temp;
  jcdctmgr_coef_view output_ptr;
  jcdctmgr_dtbl_view div_view, workspace_view;

  if (coef_block == NULL || divisors == NULL || workspace == NULL)
    J_SAFE_ABORT();
  output_ptr = jcdctmgr_coefs(coef_block, DCTSIZE2);
  div_view = jcdctmgr_dtbl(divisors, DCTSIZE2 * 4);
  workspace_view = jcdctmgr_dtbl(workspace, DCTSIZE2);

#if BITS_IN_JSAMPLE == 8

  UDCTELEM recip, corr;
  int shift;
  UDCTELEM2 product;

  for (i = 0; i < DCTSIZE2; i++) {
    temp = workspace_view[i];
    recip = div_view[i + DCTSIZE2 * 0];
    corr =  div_view[i + DCTSIZE2 * 1];
    shift = div_view[i + DCTSIZE2 * 3];

    if (temp < 0) {
      temp = -temp;
      product = (UDCTELEM2)(temp + corr) * recip;
      product >>= shift + sizeof(DCTELEM) * 8;
      temp = (DCTELEM)product;
      temp = -temp;
    } else {
      product = (UDCTELEM2)(temp + corr) * recip;
      product >>= shift + sizeof(DCTELEM) * 8;
      temp = (DCTELEM)product;
    }
    output_ptr[i] = (JCOEF)temp;
  }

#else

  register DCTELEM qval;

  for (i = 0; i < DCTSIZE2; i++) {
    qval = div_view[i];
    temp = workspace_view[i];
    /* Divide the coefficient value by qval, ensuring proper rounding.
     * Since C does not specify the direction of rounding for negative
     * quotients, we have to force the dividend positive for portability.
     *
     * In most files, at least half of the output values will be zero
     * (at default quantization settings, more like three-quarters...)
     * so we should ensure that this case is fast.  On many machines,
     * a comparison is enough cheaper than a divide to make a special test
     * a win.  Since both inputs will be nonnegative, we need only test
     * for a < b to discover whether a/b is 0.
     * If your machine's division is fast enough, define FAST_DIVIDE.
     */
#ifdef FAST_DIVIDE
#define DIVIDE_BY(a, b)  a /= b
#else
#define DIVIDE_BY(a, b)  if (a >= b) a /= b;  else a = 0
#endif
    if (temp < 0) {
      temp = -temp;
      temp += qval >> 1;        /* for rounding */
      DIVIDE_BY(temp, qval);
      temp = -temp;
    } else {
      temp += qval >> 1;        /* for rounding */
      DIVIDE_BY(temp, qval);
    }
    output_ptr[i] = (JCOEF)temp;
  }

#endif

}


/*
 * Perform forward DCT on one or more blocks of a component.
 *
 * The input samples are taken from the sample_data[] array starting at
 * position start_row/start_col, and moving to the right for any additional
 * blocks. The quantized coefficients are returned in coef_blocks[].
 */

METHODDEF(void)
forward_DCT(j_compress_ptr cinfo, jpeg_component_info *compptr,
            _JSAMPARRAY sample_data, JBLOCKROW coef_blocks,
            JDIMENSION start_row, JDIMENSION start_col, JDIMENSION num_blocks)
/* This version is used for integer DCT implementations. */
{
  /* This routine is heavily used, so it's worth coding it tightly. */
  my_fdct_ptr fdct = jcdctmgr_fdct(cinfo->fdct);
  jcdctmgr_dtbl_view divisors = fdct->divisors[compptr->quant_tbl_no];
  jcdctmgr_dtbl_view workspace;
  jcdctmgr_array_view samples;
  jcdctmgr_block_view blocks;
  JDIMENSION bi;

  /* Make sure the compiler doesn't look up these every pass */
  forward_DCT_method_ptr do_dct = fdct->dct;
  convsamp_method_ptr do_convsamp = fdct->convsamp;
  quantize_method_ptr do_quantize = fdct->quantize;
  workspace = fdct->workspace;

  if (sample_data == NULL || coef_blocks == NULL)
    J_SAFE_ABORT();
  samples = jcdctmgr_rows(sample_data, (size_t)(start_row + DCTSIZE));
  samples += start_row;         /* fold in the vertical offset once */
  blocks = jcdctmgr_blocks(coef_blocks, (size_t)num_blocks);

  for (bi = 0; bi < num_blocks; bi++, start_col += DCTSIZE) {
    /* Load data into workspace, applying unsigned->signed conversion */
#ifdef WITH_PROFILE
    cinfo->master->start = getTime();
#endif
    (*do_convsamp) (samples, start_col, workspace);
#ifdef WITH_PROFILE
    cinfo->master->convsamp_elapsed += getTime() - cinfo->master->start;
    cinfo->master->convsamp_msamples += (double)DCTSIZE2 / 1000000.;
#endif

    /* Perform the DCT */
#ifdef WITH_PROFILE
    cinfo->master->start = getTime();
#endif
    (*do_dct) (workspace);
#ifdef WITH_PROFILE
    cinfo->master->fdct_elapsed += getTime() - cinfo->master->start;
    cinfo->master->fdct_mcoeffs += (double)DCTSIZE2 / 1000000.;
#endif

    /* Quantize/descale the coefficients, and store into coef_blocks[] */
#ifdef WITH_PROFILE
    cinfo->master->start = getTime();
#endif
    (*do_quantize) (jcdctmgr_coefs(blocks[bi], DCTSIZE2), divisors, workspace);
#ifdef WITH_PROFILE
    cinfo->master->quantize_elapsed += getTime() - cinfo->master->start;
    cinfo->master->quantize_mcoeffs += (double)DCTSIZE2 / 1000000.;
#endif
  }
}


#ifdef DCT_FLOAT_SUPPORTED

METHODDEF(void)
convsamp_float(_JSAMPARRAY sample_data, JDIMENSION start_col,
               FAST_FLOAT *workspace)
{
  register jcdctmgr_fdtbl_view workspaceptr;
  register jcdctmgr_row_view elemptr;
  register int elemr;
  jcdctmgr_array_view samples;
  jcdctmgr_fdtbl_view workspace_view;

  if (sample_data == NULL || workspace == NULL)
    J_SAFE_ABORT();
  samples = jcdctmgr_rows(sample_data, DCTSIZE);
  workspace_view = jcdctmgr_fdtbl(workspace, DCTSIZE2);
  workspaceptr = workspace_view;
  for (elemr = 0; elemr < DCTSIZE; elemr++) {
    elemptr = jcdctmgr_row(samples[elemr],
                           (size_t)(start_col + DCTSIZE)) + start_col;
#if DCTSIZE == 8                /* unroll the inner loop */
    *workspaceptr++ = (FAST_FLOAT)((*elemptr++) - _CENTERJSAMPLE);
    *workspaceptr++ = (FAST_FLOAT)((*elemptr++) - _CENTERJSAMPLE);
    *workspaceptr++ = (FAST_FLOAT)((*elemptr++) - _CENTERJSAMPLE);
    *workspaceptr++ = (FAST_FLOAT)((*elemptr++) - _CENTERJSAMPLE);
    *workspaceptr++ = (FAST_FLOAT)((*elemptr++) - _CENTERJSAMPLE);
    *workspaceptr++ = (FAST_FLOAT)((*elemptr++) - _CENTERJSAMPLE);
    *workspaceptr++ = (FAST_FLOAT)((*elemptr++) - _CENTERJSAMPLE);
    *workspaceptr++ = (FAST_FLOAT)((*elemptr++) - _CENTERJSAMPLE);
#else
    {
      register int elemc;
      for (elemc = DCTSIZE; elemc > 0; elemc--)
        *workspaceptr++ = (FAST_FLOAT)((*elemptr++) - _CENTERJSAMPLE);
    }
#endif
  }
}


METHODDEF(void)
quantize_float(JCOEFPTR coef_block, FAST_FLOAT *divisors,
               FAST_FLOAT *workspace)
{
  register FAST_FLOAT temp;
  register int i;
  register jcdctmgr_coef_view output_ptr;
  jcdctmgr_fdtbl_view div_view, workspace_view;

  if (coef_block == NULL || divisors == NULL || workspace == NULL)
    J_SAFE_ABORT();
  output_ptr = jcdctmgr_coefs(coef_block, DCTSIZE2);
  div_view = jcdctmgr_fdtbl(divisors, DCTSIZE2);
  workspace_view = jcdctmgr_fdtbl(workspace, DCTSIZE2);

  for (i = 0; i < DCTSIZE2; i++) {
    /* Apply the quantization and scaling factor */
    temp = workspace_view[i] * div_view[i];

    /* Round to nearest integer.
     * Since C does not specify the direction of rounding for negative
     * quotients, we have to force the dividend positive for portability.
     * The maximum coefficient size is +-16K (for 12-bit data), so this
     * code should work for either 16-bit or 32-bit ints.
     */
    output_ptr[i] = (JCOEF)((int)(temp + (FAST_FLOAT)16384.5) - 16384);
  }
}


METHODDEF(void)
forward_DCT_float(j_compress_ptr cinfo, jpeg_component_info *compptr,
                  _JSAMPARRAY sample_data, JBLOCKROW coef_blocks,
                  JDIMENSION start_row, JDIMENSION start_col,
                  JDIMENSION num_blocks)
/* This version is used for floating-point DCT implementations. */
{
  /* This routine is heavily used, so it's worth coding it tightly. */
  my_fdct_ptr fdct = jcdctmgr_fdct(cinfo->fdct);
  jcdctmgr_fdtbl_view divisors = fdct->float_divisors[compptr->quant_tbl_no];
  jcdctmgr_fdtbl_view workspace;
  jcdctmgr_array_view samples;
  jcdctmgr_block_view blocks;
  JDIMENSION bi;


  /* Make sure the compiler doesn't look up these every pass */
  float_DCT_method_ptr do_dct = fdct->float_dct;
  float_convsamp_method_ptr do_convsamp = fdct->float_convsamp;
  float_quantize_method_ptr do_quantize = fdct->float_quantize;
  workspace = fdct->float_workspace;

  if (sample_data == NULL || coef_blocks == NULL)
    J_SAFE_ABORT();
  samples = jcdctmgr_rows(sample_data, (size_t)(start_row + DCTSIZE));
  samples += start_row;         /* fold in the vertical offset once */
  blocks = jcdctmgr_blocks(coef_blocks, (size_t)num_blocks);

  for (bi = 0; bi < num_blocks; bi++, start_col += DCTSIZE) {
    /* Load data into workspace, applying unsigned->signed conversion */
#ifdef WITH_PROFILE
    cinfo->master->start = getTime();
#endif
    (*do_convsamp) (samples, start_col, workspace);
#ifdef WITH_PROFILE
    cinfo->master->convsamp_elapsed += getTime() - cinfo->master->start;
    cinfo->master->convsamp_msamples += (double)DCTSIZE2 / 1000000.;
#endif

    /* Perform the DCT */
#ifdef WITH_PROFILE
    cinfo->master->start = getTime();
#endif
    (*do_dct) (workspace);
#ifdef WITH_PROFILE
    cinfo->master->fdct_elapsed += getTime() - cinfo->master->start;
    cinfo->master->fdct_mcoeffs += (double)DCTSIZE2 / 1000000.;
#endif

    /* Quantize/descale the coefficients, and store into coef_blocks[] */
#ifdef WITH_PROFILE
    cinfo->master->start = getTime();
#endif
    (*do_quantize) (jcdctmgr_coefs(blocks[bi], DCTSIZE2), divisors, workspace);
#ifdef WITH_PROFILE
    cinfo->master->quantize_elapsed += getTime() - cinfo->master->start;
    cinfo->master->quantize_mcoeffs += (double)DCTSIZE2 / 1000000.;
#endif
  }
}

#endif /* DCT_FLOAT_SUPPORTED */


/*
 * Initialize FDCT manager.
 */

GLOBAL(void)
_jinit_forward_dct(j_compress_ptr cinfo)
{
  my_fdct_ptr fdct;
  int i;

  if (cinfo->data_precision != BITS_IN_JSAMPLE)
    ERREXIT1(cinfo, JERR_BAD_PRECISION, cinfo->data_precision);

  if (cinfo->mem == NULL)
    J_SAFE_ABORT();
  fdct = jcdctmgr_fdct_from_void
    ((*cinfo->mem->alloc_small) (jcdctmgr_common(cinfo), JPOOL_IMAGE,
                                 sizeof(my_fdct_controller)));
  cinfo->fdct = &fdct->pub;
  fdct->pub.start_pass = start_pass_fdctmgr;

  /* First determine the DCT... */
  switch (cinfo->dct_method) {
#ifdef DCT_ISLOW_SUPPORTED
  case JDCT_ISLOW:
    fdct->pub._forward_DCT = forward_DCT;
#if J_SIMD_ENABLED
    if (!jsimd_set_fdct_islow(cinfo, &fdct->dct))
#endif
      fdct->dct = _jpeg_fdct_islow;
    break;
#endif
#ifdef DCT_IFAST_SUPPORTED
  case JDCT_IFAST:
    fdct->pub._forward_DCT = forward_DCT;
#if J_SIMD_ENABLED
    if (!jsimd_set_fdct_ifast(cinfo, &fdct->dct))
#endif
      fdct->dct = _jpeg_fdct_ifast;
    break;
#endif
#ifdef DCT_FLOAT_SUPPORTED
  case JDCT_FLOAT:
    fdct->pub._forward_DCT = forward_DCT_float;
#if J_SIMD_ENABLED
    if (!jsimd_set_fdct_float(cinfo, &fdct->float_dct))
#endif
      fdct->float_dct = jpeg_fdct_float;
    break;
#endif
  default:
    ERREXIT(cinfo, JERR_NOT_COMPILED);
    break;
  }

  /* ...then the supporting stages. */
  switch (cinfo->dct_method) {
#ifdef DCT_ISLOW_SUPPORTED
  case JDCT_ISLOW:
#endif
#ifdef DCT_IFAST_SUPPORTED
  case JDCT_IFAST:
#endif
#if defined(DCT_ISLOW_SUPPORTED) || defined(DCT_IFAST_SUPPORTED)
#if J_SIMD_ENABLED
    if (!jsimd_set_convsamp(cinfo, &fdct->convsamp))
#endif
      fdct->convsamp = convsamp;
#if J_SIMD_ENABLED
    if (!jsimd_set_quantize(cinfo, &fdct->quantize))
#endif
      fdct->quantize = quantize;
    break;
#endif
#ifdef DCT_FLOAT_SUPPORTED
  case JDCT_FLOAT:
#if J_SIMD_ENABLED
    if (!jsimd_set_convsamp_float(cinfo, &fdct->float_convsamp))
#endif
      fdct->float_convsamp = convsamp_float;
#if J_SIMD_ENABLED
    if (!jsimd_set_quantize_float(cinfo, &fdct->float_quantize))
#endif
      fdct->float_quantize = quantize_float;
    break;
#endif
  default:
    ERREXIT(cinfo, JERR_NOT_COMPILED);
    break;
  }

  /* Allocate workspace memory */
#ifdef DCT_FLOAT_SUPPORTED
  if (cinfo->dct_method == JDCT_FLOAT)
    fdct->float_workspace = jcdctmgr_fdtbl_from_void
      ((*cinfo->mem->alloc_small) (jcdctmgr_common(cinfo), JPOOL_IMAGE,
                                   sizeof(FAST_FLOAT) * DCTSIZE2), DCTSIZE2);
  else
#endif
    fdct->workspace = jcdctmgr_dtbl_from_void
      ((*cinfo->mem->alloc_small) (jcdctmgr_common(cinfo), JPOOL_IMAGE,
                                   sizeof(DCTELEM) * DCTSIZE2), DCTSIZE2);

  /* Mark divisor tables unallocated */
  for (i = 0; i < NUM_QUANT_TBLS; i++) {
    fdct->divisors[i] = NULL;
#ifdef DCT_FLOAT_SUPPORTED
    fdct->float_divisors[i] = NULL;
#endif
  }
}

#endif /* defined(DCT_ISLOW_SUPPORTED) || defined(DCT_IFAST_SUPPORTED) ||
          defined(DCT_FLOAT_SUPPORTED) */
