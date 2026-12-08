// RAM stub for the first backup / Klipper flash of a P3 control board that still runs its original
// firmware. The original firmware enters the STM32 ROM bootloader with all GPIOs reset, so PB7 (the CM3's
// supply enable) floats and the CM3 may lose power. Loaded into RAM by the ROM bootloader ("write memory"
// + "go", within a fraction of a second after the jump), this stub drives PB7 (and PB6) high at once,
// locks their configuration (GPIO LCKR, holds until the next MCU reset), puts the rest back to reset state
// and re-enters the ROM bootloader without a reset. The long read / write then runs with the CM3 powered.
// Same sequence as the board code's bootloader entry (p3board_rom_bootloader).
//
// Build: arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -Os -nostdlib -ffreestanding -Wl,-T,romstub.ld
//        romstub.c -o romstub.elf && arm-none-eabi-objcopy -O binary romstub.elf romstub.bin
//
// This file may be distributed under the terms of the GNU GPLv3 license.
#include <stdint.h>

#define REG(a) (*(volatile uint32_t *)(a))
#define RCC          0x40023800u
#define RCC_CR       REG(RCC + 0x00)
#define RCC_PLLCFGR  REG(RCC + 0x04)
#define RCC_CFGR     REG(RCC + 0x08)
#define RCC_CIR      REG(RCC + 0x0c)
#define RCC_AHB1RSTR REG(RCC + 0x10)
#define RCC_APB1RSTR REG(RCC + 0x20)
#define RCC_APB2RSTR REG(RCC + 0x24)
#define RCC_AHB1ENR  REG(RCC + 0x30)
#define RCC_APB2ENR  REG(RCC + 0x44)
#define GPIOB        0x40020400u
#define GPIOB_MODER  REG(GPIOB + 0x00)
#define GPIOB_OTYPER REG(GPIOB + 0x04)
#define GPIOB_PUPDR  REG(GPIOB + 0x0c)
#define GPIOB_ODR    REG(GPIOB + 0x14)
#define GPIOB_BSRR   REG(GPIOB + 0x18)
#define GPIOB_LCKR   REG(GPIOB + 0x1c)
#define SYSCFG_MEMRMP REG(0x40013800u)
#define SYST_CTRL    REG(0xe000e010u)
#define SYST_LOAD    REG(0xe000e014u)
#define SYST_VAL     REG(0xe000e018u)
#define NVIC_ICER(n) REG(0xe000e180u + 4 * (n))
#define NVIC_ICPR(n) REG(0xe000e280u + 4 * (n))
#define SCB_ICSR     REG(0xe000ed04u)
#define SCB_VTOR     REG(0xe000ed08u)

#define KEEP ((1u << 6) | (1u << 7))
#define LCKK (1u << 16)

void stub_main(void);
extern uint32_t _stack_top;

// vector table for the bootloader's "go": SP, then the entry point
__attribute__((section(".vectors"), used))
const void *const stub_vectors[2] = { &_stack_top, (void *)stub_main };

__attribute__((noreturn)) void
stub_main(void)
{
    asm volatile("cpsid i" ::: "memory");
    // first of all: PB7 (CM3 supply) and PB6 output high
    RCC_AHB1ENR |= 1u << 1;                         // GPIOB clock
    (void)RCC_AHB1ENR;
    GPIOB_BSRR = KEEP;
    GPIOB_MODER = (GPIOB_MODER & ~(0xfu << 12)) | (0x5u << 12);
    GPIOB_LCKR = LCKK | KEEP;
    GPIOB_LCKR = KEEP;
    GPIOB_LCKR = LCKK | KEEP;
    (void)GPIOB_LCKR;
    (void)GPIOB_LCKR;

    SYST_CTRL = 0;
    SYST_LOAD = 0;
    SYST_VAL = 0;
    for (int i = 0; i < 8; i++) {
        NVIC_ICER(i) = 0xffffffffu;
        NVIC_ICPR(i) = 0xffffffffu;
    }
    SCB_ICSR = (1u << 25) | (1u << 27);             // PENDSTCLR, PENDSVCLR

    // clocks back to reset state: SYSCLK from HSI, PLL off and reset
    RCC_CR |= 1u;                                   // HSION
    while (!(RCC_CR & 2u))                          // HSIRDY
        ;
    RCC_CFGR = 0;
    while (RCC_CFGR & 0xcu)                         // SWS
        ;
    RCC_CR &= ~(1u << 24);                          // PLLON
    RCC_PLLCFGR = 0x24003010u;
    RCC_CIR = 0;

    // peripherals and GPIO ports A, C, D, E, H to reset state; port B by hand (locked pins keep their mode)
    RCC_APB1RSTR = 0xffffffffu;
    RCC_APB1RSTR = 0;
    RCC_APB2RSTR = 0xffffffffu;
    RCC_APB2RSTR = 0;
    RCC_AHB1RSTR = (1u << 0) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 7);
    RCC_AHB1RSTR = 0;
    GPIOB_MODER = 0x00000280u;
    GPIOB_OTYPER = 0;
    GPIOB_PUPDR = 0x00000100u;
    GPIOB_ODR = KEEP;

    // system memory at 0, bootloader vector table, jump
    RCC_APB2ENR |= 1u << 14;                        // SYSCFG clock
    (void)RCC_APB2ENR;
    SYSCFG_MEMRMP = 1;
    SCB_VTOR = 0x1fff0000u;
    uint32_t sp = REG(0x1fff0000u);
    uint32_t pc = REG(0x1fff0004u);
    asm volatile("msr control, %0\n"
                 "isb\n"
                 "msr msp, %1\n"
                 "cpsie i\n"
                 "bx %2\n"
                 : : "r"(0), "r"(sp), "r"(pc) : "memory");
    for (;;)
        ;
}
