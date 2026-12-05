/* Host shims for the gaokun-snd backend ported to EwokOS user space.
 * The reference driver runs on the Gaokun3 systemd host; here the same
 * logic runs on ewoksys: monotonic time comes from kernel_tic_nsec and
 * sleeps from usleep (the backend is only ever driven from the soundd
 * feeder thread, never from an IPC handler context). */
#ifndef GK_HOST_H
#define GK_HOST_H

#include <stdint.h>
#include <unistd.h>
#include <ewoksys/klog.h>
#include <ewoksys/kernel_tic.h>

static inline uint64_t gk_now_ns(void) {
    uint64_t ns = 0;
    if (kernel_tic_nsec(&ns) != 0)
        return 0;
    return ns;
}

static inline void gk_sleep_ns(uint64_t ns) {
    usleep((useconds_t)((ns + 999) / 1000));
}

#endif