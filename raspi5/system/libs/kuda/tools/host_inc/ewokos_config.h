/* Host-oracle stand-in for the staged SDK <ewokos_config.h>: the kudacc-v3d
 * host build reaches <g2dclient/g2dclient.h> (v3d_blob.c wire format) through
 * the source include path, and its <ewoksys/ewokdef.h> pull needs only the
 * address type + stack constants on the host (same shim as the nvcompiler
 * tests/host/host_inc one). */
#ifndef ewokos_config_H
#define ewokos_config_H

#include <stdint.h>

typedef uint64_t ewokos_addr_t;

#define EWOK_STACK_ALIGN      16U
#define EWOK_STACK_INIT_BIAS  0U

#endif