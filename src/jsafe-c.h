/*
 * jsafe-c.h
 *
 * Safe C annotations used by libjpeg-turbo's public and internal headers.
 * Keep every annotation behind a project macro: stock compilers must see the
 * same declarations and structure layouts as before Safe C support was added.
 *
 * In particular, do not add __bidi_indexable to a public, copyable structure.
 * It is a fat pointer and changes the ABI.  Caller-owned buffers remain plain
 * (or _Unchecked where the API explicitly treats them as opaque borrows); a
 * bounded view is forged at the point of use when the corresponding count is
 * available.
 */

#ifndef JPEG_SAFE_C_H
#define JPEG_SAFE_C_H

#if defined(__SAFE_C__) && !defined(__INTELLISENSE__)
#define J_NULLABLE                 _Nullable
#define J_UNCHECKED                _Unchecked
#define J_OWNED                    _Owned
#define J_STATIC                   _Static
#define J_NOESCAPE                 _Noescape
#define J_SINGLE                   __single
#define J_UNSAFE_INDEXABLE         __unsafe_indexable
#define J_COUNTED_BY(n)            __counted_by(n)
#define J_COUNTED_BY_OR_NULL(n)    __counted_by_or_null(n)
#define J_SIZED_BY(n)              __sized_by(n)
#define J_SIZED_BY_OR_NULL(n)      __sized_by_or_null(n)
#define J_NULL_TERMINATED          __null_terminated
#define J_UNSAFE                   __unsafe
/* Function-level trust boundary for audited NEON kernels.  The caller
 * supplies the row/plane extents described at each kernel; vector builtins
 * cannot express those extents to Safe C. */
#define J_SIMD_UNSAFE              __unsafe
#define J_UNSAFE_BEGIN             __unsafe {
#define J_UNSAFE_END               }
/* Safe C's forge third argument is a byte count.  The element-count wrapper
 * derives the pointee size from T; J_FORGE_BYTES handles byte-count callers. */
#define J_FORGE_BIDI(T, p, n)      __unsafe_forge_bidi_indexable(T, p, (n) * sizeof(*(T)0))
#define J_FORGE_BYTES(T, p, n)     __unsafe_forge_bidi_indexable(T, p, n)
#define J_FORGE_SINGLE(T, p)       __unsafe_forge_single(T, p)
#define J_NULL_TERM_TO_INDEXABLE(p) __null_terminated_to_indexable(p)
/*
 * Stock builds retain the legacy API behavior for these internal checks.
 * Safe C builds trap violations of internal invariants instead.
 */
#define J_SAFE_ABORT()             abort()
#else
#define J_NULLABLE
#define J_UNCHECKED
#define J_OWNED
#define J_STATIC
#define J_NOESCAPE
#define J_SINGLE
#define J_UNSAFE_INDEXABLE
#define J_COUNTED_BY(n)
#define J_COUNTED_BY_OR_NULL(n)
#define J_SIZED_BY(n)
#define J_SIZED_BY_OR_NULL(n)
#define J_NULL_TERMINATED
#define J_UNSAFE
#define J_SIMD_UNSAFE
#define J_UNSAFE_BEGIN             do {
#define J_UNSAFE_END               } while (0)
#define J_FORGE_BIDI(T, p, n)      ((T)(p))
#define J_FORGE_BYTES(T, p, n)     ((T)(p))
#define J_FORGE_SINGLE(T, p)       ((T)(p))
#define J_NULL_TERM_TO_INDEXABLE(p) (p)
#define J_SAFE_ABORT()             ((void)0)
#endif

#endif /* JPEG_SAFE_C_H */
