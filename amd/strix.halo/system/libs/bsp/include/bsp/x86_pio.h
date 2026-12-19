#ifndef BSP_X86_PIO_H
#define BSP_X86_PIO_H

#include <stdint.h>
#include <x86_platform.h>
#include <ewoksys/syscall.h>

static inline uint32_t x86_pci_cfg_address(uint8_t bus, uint8_t dev,
        uint8_t func, uint8_t offset) {
    return ((uint32_t)bus << 16) | ((uint32_t)dev << 11) |
           ((uint32_t)func << 8) | offset;
}

static inline uint32_t x86_pci_read32(uint8_t bus, uint8_t dev,
        uint8_t func, uint8_t offset) {
    return (uint32_t)syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_PCI_READ32,
            x86_pci_cfg_address(bus, dev, func, offset & 0xFC), 0);
}

static inline void x86_pci_write16(uint8_t bus, uint8_t dev,
        uint8_t func, uint8_t offset, uint16_t value) {
    syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_PCI_WRITE16,
            x86_pci_cfg_address(bus, dev, func, offset), value);
}

static inline void x86_pci_write32(uint8_t bus, uint8_t dev,
        uint8_t func, uint8_t offset, uint32_t value) {
    syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_PCI_WRITE32,
            x86_pci_cfg_address(bus, dev, func, offset), value);
}

static inline void io_wait(void) {
	__asm__ volatile ("outb %%al, $0x80" : : "a"(0));
}

static inline uint8_t x86_inb(uint16_t port) {
	uint8_t value;
	__asm__ volatile ("inb %1, %0" : "=a"(value) : "Nd"(port));
	return value;
}

static inline uint16_t x86_inw(uint16_t port) {
	uint16_t value;
	__asm__ volatile ("inw %1, %0" : "=a"(value) : "Nd"(port));
	return value;
}

static inline uint32_t x86_inl(uint16_t port) {
	uint32_t value;
	__asm__ volatile ("inl %1, %0" : "=a"(value) : "Nd"(port));
	return value;
}

static inline void x86_outb(uint16_t port, uint8_t value) {
	__asm__ volatile ("outb %0, %1" : : "a"(value), "Nd"(port));
}

static inline void x86_outw(uint16_t port, uint16_t value) {
	__asm__ volatile ("outw %0, %1" : : "a"(value), "Nd"(port));
}

static inline void x86_outl(uint16_t port, uint32_t value) {
	__asm__ volatile ("outl %0, %1" : : "a"(value), "Nd"(port));
}

#endif
