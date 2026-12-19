#ifndef X86_MSIX_H
#define X86_MSIX_H

#include <stdint.h>
#include <stdbool.h>

#define X86_MSIX_VECTOR_FIRST 0x40u
#define X86_MSIX_VECTOR_LAST 0x7fu
#define X86_MSIX_VECTOR_COUNT 64u

#define X86_PLATFORM_MSIX_ALLOC 0x109u
#define X86_PLATFORM_MSIX_ARM 0x10au
#define X86_PLATFORM_MSIX_MASK 0x10bu
#define X86_PLATFORM_MSIX_RELEASE 0x10cu
#define X86_PLATFORM_MSIX_STATUS 0x10du

#define X86_MSIX_ALLOCATED (1u << 0)
#define X86_MSIX_ARMED (1u << 1)
#define X86_MSIX_MASKED (1u << 2)
#define X86_MSIX_RETIRED (1u << 3)

#define X86_MSIX_TABLE_VA UINT64_C(0x803c000000)
#define X86_MSIX_IOMMU_VA UINT64_C(0x803b000000)

typedef struct {
    uint16_t segment, devid, entry, reserved0;
    uint32_t token, vector, count, flags;
    uint64_t received;
} x86_msix_request_t;

int32_t x86_msix_control(uint32_t op, x86_msix_request_t *req);
int x86_msix_irq_mask(uint32_t vector, bool masked);
void x86_msix_note_irq(uint32_t vector);

#endif
