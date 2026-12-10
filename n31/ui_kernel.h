#ifndef N31_UI_KERNEL_H
#define N31_UI_KERNEL_H
/* Applies the settings handed over as ds5-gui.bin and starts the touch
 * panel. Call after the other boot settings, before ui_start(). */
void ui_kernel_boot(void);
/* bridge.c */
void bridge_pair(void);
void bridge_exit(void) __attribute__((noreturn));
#endif
