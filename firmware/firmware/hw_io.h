#ifndef XL330_HW_IO_H
#define XL330_HW_IO_H
#include <stdint.h>
#include <stddef.h>
/* Platform boundary: production performs volatile MMIO; tests provide a map. */
#if defined(__arm__) && !defined(PLATFORM_UART_TEST)
static inline uint32_t hw_read32(uintptr_t address) { return *(volatile uint32_t *)address; }
static inline void hw_write32(uintptr_t address, uint32_t value) { *(volatile uint32_t *)address = value; }
#define HW_IO_INLINE 1
#else
uint32_t hw_read32(uintptr_t address);
void hw_write32(uintptr_t address, uint32_t value);
#endif
/* ARMv6-M has short register-relative word loads and stores. Keep a shared
 * peripheral base visible to register allocation during boot instead of
 * folding every register address into a separate absolute literal. Matching
 * input/output operands share a register; the empty template emits no code. */
static inline uintptr_t boot_peripheral_base(uintptr_t address)
{
    __asm__ ("" : "+r"(address));
    return address;
}

/* Monotonic microseconds modulo2^32, also valid before interrupts are enabled. */
uint32_t hw_micros(void);
void hw_relax(void);
#endif
