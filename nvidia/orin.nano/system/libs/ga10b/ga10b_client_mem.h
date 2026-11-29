#ifndef GA10B_CLIENT_MEM_H
#define GA10B_CLIENT_MEM_H

#include <stdint.h>

int ga10b_client_mem_alloc(uint32_t size, void** va, uint64_t* phy);
void ga10b_client_mem_free(void* va, uint32_t size);

#endif
