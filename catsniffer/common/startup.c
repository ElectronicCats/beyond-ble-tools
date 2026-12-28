// SPDX-FileCopyrightText: 2026
// SPDX-License-Identifier: MIT
//
// Minimal startup for the CatSniffer bare-metal apps, matched to
// cc13x2x7_cc26x2x7_nortos.lds (uses its __data_load__/__data_start__/
// __bss_start__ symbols and .resetVecs section).

#include <stdint.h>

extern int main(void);

// Symbols from the linker script
extern uint32_t __data_load__, __data_start__, __data_end__;
extern uint32_t __bss_start__, __bss_end__;
extern uint32_t _stack_end;

void Reset_Handler(void);
void Default_Handler(void) { for (;;); }

// Initial SP must be the first word of the vector table (placed at 0x0 by
// the .resetVecs section). Table is oversized safely; unused IRQs hit
// Default_Handler. No interrupts are enabled by this app.
__attribute__((section(".resetVecs"), used))
static void (*const vector_table[])(void) = {
    (void (*)(void))(&_stack_end),   // 0: initial stack pointer
    Reset_Handler,                   // 1: reset
    Default_Handler,                 // 2: NMI
    Default_Handler,                 // 3: HardFault
    Default_Handler,                 // 4: MemManage
    Default_Handler,                 // 5: BusFault
    Default_Handler,                 // 6: UsageFault
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 7-10
    Default_Handler,                 // 11: SVCall
    Default_Handler,                 // 12: DebugMon
    0, 0,                            // 13-14: reserved
    Default_Handler,                 // 15: PendSV
    Default_Handler,                 // 16: SysTick
#define IRQ(n) [17 + (n)] = Default_Handler
    IRQ(0),  IRQ(1),  IRQ(2),  IRQ(3),  IRQ(4),  IRQ(5),  IRQ(6),  IRQ(7),
    IRQ(8),  IRQ(9),  IRQ(10), IRQ(11), IRQ(12), IRQ(13), IRQ(14), IRQ(15),
    IRQ(16), IRQ(17), IRQ(18), IRQ(19), IRQ(20), IRQ(21), IRQ(22), IRQ(23),
    IRQ(24), IRQ(25), IRQ(26), IRQ(27), IRQ(28), IRQ(29), IRQ(30), IRQ(31),
    IRQ(32), IRQ(33), IRQ(34), IRQ(35), IRQ(36), IRQ(37), IRQ(38), IRQ(39),
    IRQ(40), IRQ(41), IRQ(42), IRQ(43), IRQ(44), IRQ(45), IRQ(46), IRQ(47),
};

void Reset_Handler(void) {
    uint32_t *src = &__data_load__;
    uint32_t *dst = &__data_start__;
    while (dst < &__data_end__) *dst++ = *src++;
    for (dst = &__bss_start__; dst < &__bss_end__; dst++) *dst = 0;
    (void)main();
    for (;;);
}
