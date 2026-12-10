/* Included by the standalone build of input.c. Keep the original PMU bus
 * transactions, retry deadlines, event acknowledgement and key debouncing. */
#include "home_poll.h"
extern void n31_stack_switch(uint32_t **save,uint32_t *resume);
static COLD void poll_home(void);

static uint32_t home_stack[512] __attribute__((aligned(8)));
static uint32_t *home_worker,*home_caller,home_slice;
static bool home_enabled,home_finished;
static unsigned home_checks;
static unsigned power_level,power_candidate,power_votes;
static bool power_edge;
bool n31_home_busy(void) { return home_worker!=0; }
void n31_home_enable(void) { home_enabled=true; }
bool n31_power_button_edge(void)
{
    bool e=power_edge;
    power_edge=false;
    return e;
}
static void power_sample(unsigned level)
{
    /* PMU reg7 bit5 = Power/Sleep button, active-low; 2-vote debounce. */
    unsigned pressed=!(level&0x20u);
    if (pressed==power_level) { power_votes=0; }
    else if (power_votes && pressed==power_candidate) {
        if (pressed && !power_level) power_edge=true;
        power_level=pressed;
        power_votes=0;
    } else { power_candidate=pressed; power_votes=1; }
}

static void home_checkpoint(void)
{
    if (home_enabled && home_worker && (++home_checks>=64u || USEC-home_slice>=64u))
        n31_stack_switch(&home_worker,home_caller);
}
static void home_job(void)
{
    poll_home();
    home_finished=true;
    n31_stack_switch(&home_worker,home_caller);
    __builtin_unreachable();
}
static void home_step(void)
{
    if (!home_worker) {
        home_worker=home_stack+sizeof(home_stack)/sizeof(*home_stack)-10;
        home_worker[9]=(uintptr_t)home_job;
        home_finished=false;
    }
    home_checks=0;
    home_slice=USEC;
    n31_stack_switch(&home_caller,home_worker);
    if (home_finished) home_worker=0;
}
/* Finish the current transfer before a warm reset hands the bus back. */
void n31_home_finish(void)
{
    home_enabled=false;
    if (home_worker) home_step();
}
