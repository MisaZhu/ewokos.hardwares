/* Use native libc headers before the device config's SDK compatibility macros. */
#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include <limits.h>
#include <pthread.h>
#include <time.h>
#include "../../v3dcompiler/port/mesa_config.h"
/* Host-only: the shared device config deliberately leaves HAVE_SYSCONF
 * undefined (no sysconf in the EwokOS userland), but the host oracle runs
 * on Linux/macOS where os_misc.c's sysconf path is the only portable branch.
 * Without it os_get_total_physical_memory/os_get_page_size #error out. */
#ifndef HAVE_SYSCONF
#define HAVE_SYSCONF 1
#endif
/* mesa_config.h defines these for the device GCC; clang lacks the _p
 * builtins, so drop them AFTER the config include (it sets them to 1). */
#if defined(__clang__)
#undef HAVE___BUILTIN_ADD_OVERFLOW_P
#undef HAVE___BUILTIN_SUB_OVERFLOW_P
#endif
#if defined(__APPLE__)
#ifdef __cplusplus
extern "C" {
#endif
int pthread_getcpuclockid(pthread_t thread, clockid_t *clock_id);
#ifdef __cplusplus
}
#endif
#endif