/*
 * CPU takeover for the NanoOS launcher (RetailOS 1.1.2, Cortex-A5).
 *
 * nl_takeover runs in SVC mode with the MMU on, called through the hooked
 * svc #70 selector 7 slot (the mechanism NanoApps' iOS launcher uses on this
 * firmware). It never returns:
 *   1. IRQ/FIQ/aborts off, private stack, quiesce RetailOS hardware (C).
 *   2. Clean+invalidate every data cache level to LoC, then turn off the MMU,
 *      caches and branch prediction. RetailOS maps DRAM flat (VA == PA), so
 *      execution continues here, as in the iOS launcher.
 *   3. Copy the kernel to 0x08000000 and jump. The launcher checks before
 *      the svc that this code and the staging buffer lie above the copied
 *      range, so a forward word copy is overlap-safe and cannot overwrite
 *      the running loop. Internal SRAM (live RetailOS code) is not touched.
 */
    .syntax unified
    .arm
    .text

    .global nl_takeover
    .type nl_takeover, %function
    .align 2
nl_takeover:
    cpsid   aif
    ldr     r0, =nl_stack
    add     sp, r0, #4096
    bl      nl_quiesce

    ldr     r0, =nl_args
    ldr     r8, [r0]            @ staged kernel (physical == virtual)
    ldr     r9, [r0, #4]        @ kernel size in bytes

    bl      nl_dcache_clean_inv_all

    mrc     p15, 0, r0, c1, c0, 0
    ldr     r1, =0x3805         @ M, C, Z, I, V
    bic     r0, r0, r1
    mcr     p15, 0, r0, c1, c0, 0
    isb
    mov     r0, #0
    mcr     p15, 0, r0, c7, c5, 0   @ ICIALLU
    mcr     p15, 0, r0, c7, c5, 6   @ BPIALL
    mcr     p15, 0, r0, c8, c7, 0   @ TLBIALL
    dsb
    isb

    mov     r10, #0x08000000
    mov     r2, r10
    add     r9, r9, #3
    bic     r9, r9, #3
1:  cmp     r9, #0
    beq     2f
    ldr     r3, [r8], #4
    str     r3, [r2], #4
    sub     r9, r9, #4
    b       1b
2:  dsb
    mov     r0, #0
    mcr     p15, 0, r0, c7, c5, 0   @ ICIALLU
    mcr     p15, 0, r0, c7, c5, 6   @ BPIALL
    dsb
    isb
    movw    r1, #0x1097             @ machine ID, as the upstream chainloader
    mov     r2, #0
    mov     r3, #0
    ldr     lr, =nl_reset           @ a returning kernel resets into RetailOS
    bx      r10
    .ltorg
    .size nl_takeover, . - nl_takeover

/* Clean and invalidate all data/unified cache levels up to LoC by set/way.
 * Clobbers r0-r7, r10, r11. Preserves r8, r9. No memory accesses. */
    .type nl_dcache_clean_inv_all, %function
nl_dcache_clean_inv_all:
    dmb
    mrc     p15, 1, r0, c0, c0, 1   @ CLIDR
    mov     r3, r0, lsr #23
    ands    r3, r3, #7 << 1         @ LoC * 2
    beq     5f
    mov     r10, #0                 @ level * 2
1:  add     r2, r10, r10, lsr #1    @ level * 3
    mov     r1, r0, lsr r2
    and     r1, r1, #7
    cmp     r1, #2
    blt     4f                      @ no data cache at this level
    mcr     p15, 2, r10, c0, c0, 0  @ CSSELR
    isb
    mrc     p15, 1, r1, c0, c0, 0   @ CCSIDR
    and     r2, r1, #7
    add     r2, r2, #4              @ log2(line bytes)
    movw    r4, #0x3ff
    ands    r4, r4, r1, lsr #3      @ max way
    clz     r5, r4                  @ way shift
    movw    r7, #0x7fff
    ands    r7, r7, r1, lsr #13     @ max set
2:  mov     r6, r7
3:  orr     r11, r10, r4, lsl r5
    orr     r11, r11, r6, lsl r2
    mcr     p15, 0, r11, c7, c14, 2 @ DCCISW
    subs    r6, r6, #1
    bge     3b
    subs    r4, r4, #1
    bge     2b
4:  add     r10, r10, #2
    cmp     r3, r10
    bgt     1b
5:  mov     r10, #0
    mcr     p15, 2, r10, c0, c0, 0
    dsb
    isb
    bx      lr
    .size nl_dcache_clean_inv_all, . - nl_dcache_clean_inv_all

/* Watchdog + PMGR reset back into RetailOS (MMU off, physical MMIO). */
    .global nl_takeover_end
    .type nl_reset, %function
nl_reset:
    movw    r0, #0x4a00
    movt    r0, #0x0010
    movw    r1, #0x0000
    movt    r1, #0x3c80
    str     r0, [r1]
    movw    r1, #0x0000
    movt    r1, #0x3c50
    mov     r0, #0xa5
    str     r0, [r1, #0x50]
1:  wfi
    b       1b
nl_takeover_end:
    .size nl_reset, . - nl_reset
