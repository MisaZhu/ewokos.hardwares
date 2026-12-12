#ifndef K3_HART_H
#define K3_HART_H

/* 8 X100 (hart 0-7, general scheduler) + 8 A100 (hart 8-15, AI domain). */
#define K3_HART_MAX 16
#define K3_X100_CORES 8
#define K3_HART_STACK_SIZE (16 * 1024)

#endif
