/* Automatic selection follows the Pico's advertised name prefixes. Basic
 * inquiry has no name, so ask peripheral candidates after inquiry completes. */
static bool discovery_select(const uint8_t addr[6],const uint8_t cod[3],
                             const uint8_t *name,unsigned len)
{
    if (ds5_rejected(addr)) return false;
    bool named=len>=9 && !memcmp(name,"DualSense",9);
    bool generic=len>=19 && !memcmp(name,"Wireless Controller",19) && (cod[1]&31)==5;
    if (!named && !generic) return false;
    memcpy(bt.peer,addr,6);
    check_device_id=generic;
    found=1;
    return true;
}
static void cancel_inquiry(void)
{
    if (!cmd_credits || ds5_uart_size || (UART(0x18)&0x200u)) return;
    cancel_waiting=false;
    expect=0x0402;
    ds5_submit_command(expect,NULL,0);
}
static void request_name(void)
{
    if (!cmd_credits || ds5_uart_size || (UART(0x18)&0x200u)) return;
    uint8_t params[10]={0,0,0,0,0,0,1,0,0,0};
    memcpy(params,bt_devs[naming-1].addr,6);
    name_waiting=false;
    expect=0x0419;
    ds5_submit_command(expect,params,sizeof(params));
    step(BT_INQ);
}
static void inquiry_results(const uint8_t *p,unsigned n)
{
    unsigned count=p[3], code=p[1];
    if (!count || (code==0x2f ? count!=1 || n!=258 : n!=4+14*count)) return;
    const uint8_t *name=NULL;
    unsigned name_len=0;
    if (code==0x2f) {
        for (unsigned at=18;at<n && p[at];) {
            unsigned length=p[at++];
            if (length>n-at) return;
            if (p[at]==9 || (p[at]==8 && !name)) {
                name=p+at+1;
                name_len=length-1;
            }
            at+=length;
        }
    }
    for (unsigned i=0;i<count;++i) {
        const uint8_t *addr=p+4+6*i;
        const uint8_t *cod=p+4+count*(code==2 ? 9 : 8)+3*i;
        if (!central && name && discovery_select(addr,cod,name,name_len)) {
            cancel_waiting=true;
            cancel_inquiry();
            return;
        }
        if (central || (!name_len && (cod[1]&31)==5 && !ds5_rejected(addr))) {
            struct bt_dev *d=dev_add(addr,cod);
            if (d && name_len) set_name(d,name,name_len);
        }
    }
}
