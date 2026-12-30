/* EwokOS device-build shim for drm-uapi/drm.h.
 *
 * drm.h takes its non-Linux branch on EwokOS and includes <sys/ioccom.h>
 * (a BSD header) for the _IO/_IOR/_IOW/_IOWR encoding macros. The EwokOS
 * libc has neither that header nor those macros in <sys/ioctl.h>.
 *
 * This header shadows it: port/ is first on the include path (same
 * mechanism as port/assert.h). On real BSD/macOS hosts (the kudacc
 * host-oracle flow) we defer to the system header via #include_next;
 * on EwokOS we supply the standard Linux-style encoding. The values are
 * compile-time only - drm.h is pulled in solely for drm_fourcc.h format
 * defines, no ioctl is ever issued by the compiler.
 */
#ifndef M4_AGXC_PORT_SYS_IOCCOM_H
#define M4_AGXC_PORT_SYS_IOCCOM_H

#if defined(__APPLE__) || defined(__FreeBSD__) || defined(__NetBSD__) || \
    defined(__OpenBSD__) || defined(__DragonFly__)
#include_next <sys/ioccom.h>
#else

#define _IOC_NRBITS   8
#define _IOC_TYPEBITS 8
#define _IOC_SIZEBITS 14
#define _IOC_DIRBITS  2

#define _IOC_NRSHIFT   0
#define _IOC_TYPESHIFT (_IOC_NRSHIFT + _IOC_NRBITS)
#define _IOC_SIZESHIFT (_IOC_TYPESHIFT + _IOC_TYPEBITS)
#define _IOC_DIRSHIFT  (_IOC_SIZESHIFT + _IOC_SIZEBITS)

#define _IOC_NONE  0U
#define _IOC_WRITE 1U
#define _IOC_READ  2U

#define _IOC(dir, type, nr, size) \
    (((dir)  << _IOC_DIRSHIFT)  | \
     ((type) << _IOC_TYPESHIFT) | \
     ((nr)   << _IOC_NRSHIFT)   | \
     ((size) << _IOC_SIZESHIFT))

#define _IO(type, nr)        _IOC(_IOC_NONE, (type), (nr), 0)
#define _IOR(type, nr, size) _IOC(_IOC_READ, (type), (nr), sizeof(size))
#define _IOW(type, nr, size) _IOC(_IOC_WRITE, (type), (nr), sizeof(size))
#define _IOWR(type, nr, size) \
    _IOC(_IOC_READ | _IOC_WRITE, (type), (nr), sizeof(size))

#endif /* BSD host vs EwokOS */
#endif /* M4_AGXC_PORT_SYS_IOCCOM_H */