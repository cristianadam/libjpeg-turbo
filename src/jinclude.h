/*
 * jinclude.h
 *
 * This file was part of the Independent JPEG Group's software:
 * Copyright (C) 1991-1994, Thomas G. Lane.
 * libjpeg-turbo Modifications:
 * Copyright (C) 2022-2023, D. R. Commander.
 * For conditions of distribution and use, see the accompanying README.ijg
 * file.
 *
 * This file exists to provide a single place to fix any problems with
 * including the wrong system include files.  (Common problems are taken
 * care of by the standard jconfig symbols, but on really weird systems
 * you may have to edit this file.)
 *
 * NOTE: this file is NOT intended to be included by applications using the
 * JPEG library.  Most applications need only include jpeglib.h.
 */

#ifndef __JINCLUDE_H__
#define __JINCLUDE_H__

#include "jsafe-c.h"

/* Include auto-config file to find out which system include files we need. */

#include "jconfig.h"            /* auto configuration options */
#include "jconfigint.h"
#define JCONFIG_INCLUDED        /* so that jpeglib.h doesn't do it again */

/* Safe C ports the ARM64 NEON dispatcher and kernels.  Other architectures
 * retain their existing stock-SIMD behavior, while Safe C x86 builds stay on
 * the scalar core because their assembly is outside this port's scope. */
#if defined(WITH_SIMD) && \
    (!defined(__SAFE_C__) || defined(__aarch64__) || defined(_M_ARM64))
#define J_SIMD_ENABLED 1
#else
#define J_SIMD_ENABLED 0
#endif

/*
 * Note that the core JPEG library does not require <stdio.h>;
 * only the default error handler and data source/destination modules do.
 * But we must pull it in because of the references to FILE in jpeglib.h.
 * You can remove those references if you want to compile without <stdio.h>.
 */

#include <stddef.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/*
 * These macros/inline functions facilitate using Microsoft's "safe string"
 * functions with Visual Studio builds without the need to scatter #ifdefs
 * throughout the code base.
 */


#ifdef _MSC_VER

#define SNPRINTF(str, n, format, ...) \
  _snprintf_s(str, n, _TRUNCATE, format, ##__VA_ARGS__)

#else

#define SNPRINTF  snprintf

#endif


#ifndef NO_GETENV

#ifdef _MSC_VER

static INLINE int GETENV_S(char *buffer, size_t buffer_size, const char *name)
{
  size_t required_size;

  return (int)getenv_s(&required_size, buffer, buffer_size, name);
}

#else /* _MSC_VER */

#include <errno.h>

/* This provides a similar interface to the Microsoft/C11 getenv_s() function,
 * but other than parameter validation, it has no advantages over getenv().
 */

static INLINE int GETENV_S(char *J_NULLABLE J_COUNTED_BY_OR_NULL(buffer_size) buffer,
                           size_t buffer_size,
                           const char *J_NULLABLE J_NULL_TERMINATED name)
{
  const char *J_NULLABLE J_NULL_TERMINATED env;
  size_t env_len;

  if (!buffer) {
    if (buffer_size == 0)
      return 0;
    else
      return (errno = EINVAL);
  }
  if (buffer_size == 0)
    return (errno = EINVAL);
  if (!name) {
    *buffer = 0;
    return 0;
  }

  /* getenv() returns a terminated string which can be invalidated by a later
   * setenv().  Copy it immediately, without retaining that pointer. */
  env = getenv(name);
  if (!env)
  {
    *buffer = 0;
    return 0;
  }

  env_len = strlen(env);
  if (env_len >= buffer_size) {
    *buffer = 0;
    return ERANGE;
  }

  /* Preserve strncpy()'s zero padding without using the unavailable libc
   * function.  The counted destination and explicit source length bound both
   * operations. */
  memset(buffer, 0, buffer_size);
  memcpy(buffer, J_NULL_TERM_TO_INDEXABLE(env), env_len);
  buffer[env_len] = 0;

  return 0;
}

#endif /* _MSC_VER */

#endif /* NO_GETENV */


#ifndef NO_PUTENV

#ifdef _WIN32

#define PUTENV_S(name, value)  _putenv_s(name, value)

#else

#include <errno.h>

/* This provides a similar interface to the Microsoft _putenv_s() function, but
 * other than parameter validation, it has no advantages over setenv().
 */

/* setenv() may release storage returned by getenv().  Keep that libc-specific
 * trust boundary in one small helper; GETENV_S above copies its result at once
 * and no caller is allowed to retain a getenv() pointer across this wrapper. */
J_UNSAFE static INLINE int J_SETENV(const char *J_NULL_TERMINATED J_NOESCAPE name,
                                    const char *J_NULL_TERMINATED J_NOESCAPE value)
{
  setenv(name, value, 1);
  return errno;
}

static INLINE int PUTENV_S(const char *J_NULLABLE J_NULL_TERMINATED J_NOESCAPE name,
                           const char *J_NULLABLE J_NULL_TERMINATED J_NOESCAPE value)
{
  if (!name || !value)
    return (errno = EINVAL);

  return J_SETENV(name, value);
}

#endif /* _WIN32 */

#endif /* NO_PUTENV */


#endif /* JINCLUDE_H */
