/*
 * Stop RetailOS 1.1.2 hardware activity before NanoOS takes the CPU.
 *
 * Called from nl_takeover in SVC mode with IRQ/FIQ masked and the MMU still
 * on (RetailOS maps MMIO flat). The register sequence follows the published
 * NanoOS/NanoEmu chainloader research (display push, FMC, DMA, timers, VIC)
 * plus the USB soft disconnect that NanoApps' iOS launcher performs. Every
 * wait is bounded by the free-running 1 MHz counter with a loop backstop.
 * No NAND command, address or data phase is ever started.
 */
#include <stdint.h>

#define DRAM_LO          0x08000000u
#define DRAM_HI          0x0c000000u

#define OS_DISP_OBJ_PTR  0x08ae642cu   /* RetailOS 1.1.2 display object */
#define DISP_OBJ_QUIESCE 0x772u        /* byte: TE callback skips commit+push */
#define GPIO_G1_PEND     0x397000a4u
#define GPIO_G1_MASK     0x397000c4u
#define GPIO_TE_BIT      (1u << 6)
#define PANEL_XFER_BUSY  0x3830008cu
#define BLIT_STATUS      0x39000000u
#define BLIT_IRQEN       0x39000008u
#define BLIT_IRQST       0x3900000cu

#define FMC_CS_CFG       0x38a00000u
#define FMC_CTRL         0x38a00004u
#define FMC_INT_STATUS   0x38a00048u
#define FMSS_CS_STATUS   0x38a00c0cu
#define FMSS_IRQEN       0x38a00c10u
#define FMC_PEND_MASK    0x0181000eu

#define TMR_BASE         0x3c700000u
#define TMR_USEC         0x3c700084u
#define TMR_TSTAT        0x3c700118u

#define VIC0             0x38e00000u
#define VIC1             0x38e01000u

#define DWC2_DCTL        0x38400804u

enum {
    Q_LCD_BUSY    = 1u << 1,
    Q_BLIT_BUSY   = 1u << 2,
    Q_FMC_PENDING = 1u << 3,
    Q_DMA_ABORTED = 1u << 4,
    Q_DMA_STUCK   = 1u << 5,
    Q_NO_CLOCK    = 1u << 6,
    Q_DONE        = 1u << 31,
};

struct nl_args { uint32_t src, size, flags; };
extern volatile struct nl_args nl_args;

static inline uint32_t rd(uint32_t a) { return *(volatile uint32_t *)a; }
static inline void wr(uint32_t a, uint32_t v) { *(volatile uint32_t *)a = v; }
static inline void dsb(void) { __asm__ volatile("dsb" ::: "memory"); }

struct wait { uint32_t t0, us, spins; };

static void wait_start(struct wait *w, uint32_t us)
{
    w->t0 = rd(TMR_USEC);
    w->us = us;
    w->spins = 0;
}

static int wait_over(struct wait *w, uint32_t *flags)
{
    uint32_t el = rd(TMR_USEC) - w->t0;
    if (el >= w->us) return 1;
    if (++w->spins >= w->us * 16u) {
        if (!el) *flags |= Q_NO_CLOCK;
        return 1;
    }
    return 0;
}

static void stop_display(uint32_t *flags)
{
    struct wait w;
    uint32_t obj = rd(OS_DISP_OBJ_PTR);
    if (obj >= DRAM_LO && obj < DRAM_HI - DISP_OBJ_QUIESCE)
        *(volatile uint8_t *)(obj + DISP_OBJ_QUIESCE) = 1;
    wr(GPIO_G1_MASK, rd(GPIO_G1_MASK) & ~GPIO_TE_BIT);
    wr(GPIO_G1_PEND, GPIO_TE_BIT);
    dsb();
    wait_start(&w, 50000u);
    while (rd(PANEL_XFER_BUSY) & 3u)
        if (wait_over(&w, flags)) { *flags |= Q_LCD_BUSY; break; }
    wait_start(&w, 50000u);
    while (rd(BLIT_STATUS) & 2u)
        if (wait_over(&w, flags)) { *flags |= Q_BLIT_BUSY; break; }
    wr(BLIT_IRQEN, 0);
    wr(BLIT_IRQST, 1);
    dsb();
}

static void stop_fmc(uint32_t *flags)
{
    struct wait w;
    wr(FMSS_IRQEN, 0);
    dsb();
    wait_start(&w, 20000u);
    while ((rd(FMC_INT_STATUS) & FMC_PEND_MASK) || rd(FMSS_CS_STATUS))
        if (wait_over(&w, flags)) { *flags |= Q_FMC_PENDING; break; }
    wr(FMC_CTRL, 0x20u);            /* stop status polling / PIO */
    wr(FMC_CS_CFG, 1u);             /* deselect every chip */
    dsb();
    wr(FMC_INT_STATUS, 0xffffffffu);
    wr(FMSS_CS_STATUS, 0xffffffffu);
    dsb();
}

static void stop_dma(uint32_t *flags)
{
    static const uint32_t engine[2] = { 0x38200000u, 0x38700000u };
    struct wait w;
    uint32_t left = 0;
    for (unsigned e = 0; e < 2; e++)
        for (unsigned n = 0; n < 8; n++) {
            uint32_t b = engine[e];
            wr(b + 0x108u + 0x20u * n, 0);          /* last pass: unlink */
            (void)rd(b + 0x108u + 0x20u * n);
            if (rd(b + 0x110u + 0x20u * n) & 1u) left |= 1u << (8 * e + n);
        }
    dsb();
    wait_start(&w, 50000u);
    while (left) {
        for (unsigned e = 0; e < 2; e++)
            for (unsigned n = 0; n < 8; n++) {
                uint32_t bit = 1u << (8 * e + n);
                if ((left & bit) && !(rd(engine[e] + 0x110u + 0x20u * n) & 1u)) left &= ~bit;
            }
        if (left && wait_over(&w, flags)) break;
    }
    for (unsigned e = 0; e < 2; e++) {
        uint32_t b = engine[e];
        for (unsigned n = 0; n < 8; n++) {
            uint32_t c = rd(b + 0x110u + 0x20u * n);
            if (c & 1u) {
                wr(b + 0x110u + 0x20u * n, c & ~1u);
                *flags |= Q_DMA_ABORTED;
                if (rd(b + 0x110u + 0x20u * n) & 1u) *flags |= Q_DMA_STUCK;
            }
        }
        wr(b + 0x08u, 0xffffffffu);
        dsb();
    }
}

static void stop_timers(void)
{
    static const uint16_t chan[8] = { 0x000, 0x020, 0x040, 0x060, 0x0a0, 0x0c0, 0x0e0, 0x100 };
    for (unsigned n = 0; n < 8; n++) {
        uint32_t c = TMR_BASE + chan[n];
        uint32_t con = rd(c);
        wr(c + 4u, 0);                               /* stop */
        if (n < 4) wr(c, (con & ~0x77000u) | 0x70000u); /* irq off, ack pending */
        else wr(c, con & ~0x7000u);
    }
    wr(TMR_TSTAT, 0x07070707u);
    dsb();
}

static void stop_vic(void)
{
    static const uint32_t bank[2] = { VIC0, VIC1 };
    for (unsigned i = 0; i < 2; i++) {
        wr(bank[i] + 0x014u, 0xffffffffu);   /* INTENCLEAR */
        wr(bank[i] + 0x01cu, 0xffffffffu);   /* SOFTINTCLEAR */
        (void)rd(bank[i] + 0xf00u);
        wr(bank[i] + 0xf00u, 0x01010101u);   /* EOI */
    }
    wr(0x38e02008u, 0xffffffffu);
    wr(0x38e0200cu, 0xffffffffu);
    dsb();
}

void nl_quiesce(void)
{
    uint32_t flags = 0;
    stop_display(&flags);
    stop_fmc(&flags);
    stop_dma(&flags);
    stop_timers();
    stop_vic();
    wr(DWC2_DCTL, rd(DWC2_DCTL) | 2u);       /* USB soft disconnect */
    dsb();
    nl_args.flags = flags | Q_DONE;
}
