#ifndef N31_HOME_POLL_H
#define N31_HOME_POLL_H
#include <stdbool.h>

void n31_home_enable(void);
bool n31_home_busy(void);
void n31_home_finish(void);
bool n31_power_button_edge(void);
#endif
