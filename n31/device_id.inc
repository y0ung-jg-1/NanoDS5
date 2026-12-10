/* SDP PnP Information service, before pairing a generically named controller. */
uint32_t tusb_time_millis_api(void);
enum { CID_SDP=0x43 };
enum device_id_stage { ID_OFF, ID_CONNECT, ID_CONFIG, ID_QUERY, ID_CLOSE, ID_AUTH };
static struct {
    enum device_id_stage stage;
    uint16_t peer, transaction, used;
    uint8_t request_id;
    bool peer_config, our_config;
    uint8_t option_size, options[48];
    uint8_t attributes[512];
} did;
/* Give other discoverable controllers a turn after a failed identity query. */
static struct { uint8_t addr[6]; uint32_t since_ms; bool valid; } rejected[4];
static unsigned next_rejection;
static bool ds5_rejected(const uint8_t *addr)
{
    for (unsigned i=0;i<4;i++) {
        if (!rejected[i].valid) continue;
        if (tusb_time_millis_api()-rejected[i].since_ms>=30000u) rejected[i].valid=false;
        else if (eq6(addr,rejected[i].addr)) return true;
    }
    return false;
}
static void did_failed(void)
{
    if (!did.stage) return;
    unsigned i=next_rejection++%4;
    memcpy(rejected[i].addr,bt.peer,6);
    rejected[i].since_ms=tusb_time_millis_api();
    rejected[i].valid=true;
}
static void did_reset(void) { did.stage=ID_OFF; }
static unsigned le16(const uint8_t *p) { return p[0] | ((unsigned)p[1]<<8); }
static unsigned be16(const uint8_t *p) { return ((unsigned)p[0]<<8) | p[1]; }

static void did_signal(uint8_t code, const uint8_t *data, unsigned size)
{
    if (!ident) ++ident;
    did.request_id=ident++;
    sig(code,did.request_id,data,size);
}
static void did_connect(void)
{
    const uint8_t params[]={1,0,CID_SDP,0};
    step(BT_CONNECT); /* Start the identity-query deadline at ACL connection. */
    did.stage=ID_CONNECT;
    did.peer_config=did.our_config=false;
    did.peer=did.used=did.option_size=0;
    did_signal(2,params,sizeof(params));
}
static void did_query(const uint8_t *token, unsigned n)
{
    /* UUID 0x1200; request only VendorID, ProductID and VendorIDSource. */
    uint8_t req[40]={6,0,0,0,0, 0x35,3,0x19,0x12,0, 0,0xff,
                     0x35,9,0x09,2,1,0x09,2,2,0x09,2,5};
    ++did.transaction;
    req[1]=(uint8_t)(did.transaction>>8); req[2]=(uint8_t)did.transaction;
    req[4]=19+n;
    req[23]=n;
    if (n) memcpy(req+24,token,n);
    did.stage=ID_QUERY;
    acl_send(did.peer,req,24+n);
}
/* Return the exact extent of one SDP sequence. Values in the selected
 * attributes are uint16; never combine identity fields across records. */
static const uint8_t *did_sequence(const uint8_t **cursor,const uint8_t *end)
{
    const uint8_t *p=*cursor;
    if (p==end || *p<0x35 || *p>0x37) return NULL;
    unsigned bytes=1u<<(*p++-0x35);
    if ((unsigned)(end-p)<bytes) return NULL;
    uint32_t size=0;
    while (bytes--) size=(size<<8)|*p++;
    if (size>(unsigned)(end-p)) return NULL;
    *cursor=p;
    return p+size;
}
static bool did_matches(void)
{
    const uint8_t *p=did.attributes,*end=p+did.used;
    if (did_sequence(&p,end)!=end) return false;
    bool matched=false;
    while (p!=end) {
        const uint8_t *record=did_sequence(&p,end);
        if (!record) return false;
        unsigned fields=0;
        bool correct=true;
        while (p!=record) {
            if (record-p<6 || p[0]!=9 || p[3]!=9) return false;
            unsigned value=be16(p+4),bit;
            bool valid;
            switch (be16(p+1)) {
            case 0x201: bit=1; valid=value==0x054c; break;
            case 0x202: bit=2; valid=value==DS5_STANDARD_PID || value==DS5_EDGE_PID; break;
            case 0x205: bit=4; valid=value==2; break;
            default: return false;
            }
            if ((fields&bit) || !valid) correct=false;
            fields|=bit;
            p+=6;
        }
        if (correct && fields==7) matched=true;
    }
    return matched;
}
static void did_close_params(uint8_t p[4])
{
    p[0]=(uint8_t)did.peer; p[1]=(uint8_t)(did.peer>>8);
    p[2]=CID_SDP; p[3]=0;
}
static void did_response(const uint8_t *p,unsigned n)
{
    if (did.stage!=ID_QUERY || n<5 || be16(p+1)!=did.transaction) return;
    if (p[0]==7 && be16(p+3)==n-5 && n>=8) {
        unsigned bytes=be16(p+5);
        if (bytes<=sizeof(did.attributes)-did.used && bytes<=n-8) {
            unsigned more=p[7+bytes];
            if (more<=16 && 8+bytes+more==n && (bytes || !more)) {
                memcpy(did.attributes+did.used,p+7,bytes);
                did.used+=bytes;
                if (more) { did_query(p+8+bytes,more); return; }
                if (did_matches()) {
                    uint8_t params[4];
                    did_close_params(params);
                    did.stage=ID_CLOSE;
                    did_signal(6,params,4);
                    return;
                }
            }
        }
    }
    fail(0x05);
}
static void did_authenticate(void)
{
    if (!cmd_credits || ds5_uart_size || ds5_tx.count || (UART(0x18)&0x200u)) return;
    uint8_t params[]={(uint8_t)bt.handle,(uint8_t)(bt.handle>>8)};
    did.stage=ID_OFF;
    expect=0x0411;
    ds5_submit_command(expect,params,sizeof(params));
    step(BT_AUTH); phase(BT_PH_KEY);
}
static void did_config_reply(unsigned id,const uint8_t *d,unsigned n)
{
    uint8_t response[6+sizeof(did.options)]={(uint8_t)did.peer,(uint8_t)(did.peer>>8),0,0,0,0};
    if (n-4>sizeof(did.options)-did.option_size || le16(d+2)>1) { fail(0x05); return; }
    memcpy(did.options+did.option_size,d+4,n-4);
    did.option_size+=n-4;
    if (d[2]) {
        response[2]=1;
        sig(5,id,response,6);
        return;
    }
    unsigned out=6;
    for (unsigned i=0;i<did.option_size;) {
        if (did.option_size-i<2) { fail(0x05); return; }
        const uint8_t *option=did.options+i;
        unsigned bytes=option[1]+2u;
        if (bytes>did.option_size-i) { fail(0x05); return; }
        /* SDP requests fit the Classic minimum MTU. Return unsupported
         * mandatory options for renegotiation and ignore optional hints. */
        unsigned type=option[0]&127;
        if (type==1 && (bytes!=4 || le16(option+2)<48)) { fail(0x05); return; }
        if (!(option[0]&128) && type!=1 && !(type==2 && bytes==4)) {
            memcpy(response+out,option,bytes);
            out+=bytes;
        }
        i+=bytes;
    }
    did.option_size=0;
    did.peer_config=out==6;
    response[4]=did.peer_config ? 0 : 3;
    uint8_t packet[4+sizeof(response)]={5,(uint8_t)id,(uint8_t)out,0};
    memcpy(packet+4,response,out);
    acl_send(1,packet,out+4);
}
static bool did_signalling(unsigned code,unsigned id,const uint8_t *d,unsigned n)
{
    if (!did.stage) return false;
    if (code==3 && n==8 && le16(d+2)==CID_SDP && did.stage==ID_CONNECT && id==did.request_id) {
        if (le16(d+4)==1) return true;
        if (le16(d+4) || le16(d)<0x40) { fail(0x05); return true; }
        did.peer=le16(d);
        uint8_t params[]={d[0],d[1],0,0};
        did.stage=ID_CONFIG;
        did_signal(4,params,4);
    } else if (code==4 && n>=4 && le16(d)==CID_SDP && did.stage==ID_CONFIG) {
        did_config_reply(id,d,n);
    } else if (code==5 && n>=6 && le16(d)==CID_SDP && did.stage==ID_CONFIG && id==did.request_id) {
        if (le16(d+4)==4) return true; /* Configuration is pending. */
        if (le16(d+4)) { fail(0x05); return true; }
        did.our_config=!(d[2]&1);
    } else if (code==7 && n==4 && le16(d)==did.peer && le16(d+2)==CID_SDP &&
               did.stage==ID_CLOSE && id==did.request_id) {
        did.stage=ID_AUTH;
        did_authenticate();
    } else if (code==6 && n==4 && le16(d)==CID_SDP && le16(d+2)==did.peer) {
        sig(7,id,d,4);
        if (did.stage==ID_CLOSE) { did.stage=ID_AUTH; did_authenticate(); }
        else fail(0x05);
    } else if (code==1 && id==did.request_id) fail(0x05);
    else return false;
    if (did.stage==ID_CONFIG && did.peer_config && did.our_config) did_query(NULL,0);
    return true;
}
