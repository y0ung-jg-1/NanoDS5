#pragma once
/* NanoOS masks CPU IRQs. The foreground loop dispatches DWC2 events. */
#define DWC2_EP_MAX 16
extern dwc2_controller_t _dwc2_controller[1];
extern bool n31_poll_enabled;
void delay_us(uint32_t us);
static inline void dwc2_dcd_int_enable(uint8_t port) { (void)port; n31_poll_enabled = true; }
static inline void dwc2_dcd_int_disable(uint8_t port) { (void)port; n31_poll_enabled = false; }
static inline void dwc2_remote_wakeup_delay(void) { delay_us(1000); }
/* NanoOS usb_probe() brings up the board's clock gates and on-chip PHY. */
static inline void dwc2_phy_init(dwc2_regs_t *regs, uint8_t phy) { (void)regs; (void)phy; }
static inline void dwc2_phy_update(dwc2_regs_t *regs, uint8_t phy) { (void)regs; (void)phy; }
