/* Actual lean native parser -> C source dispatcher -> framed native reply. */
#define main source_bank_unit_tests
#include "source_banks_harness.c"
#undef main
#include "../../research/servoproject_runtime/lean_sts.h"

struct bridge { struct board board; struct lean_sts parser; unsigned native_reads; };
static uint8_t bridge_id(void *v) { (void)v;return 1; }
static uint8_t bridge_status(void *v) { (void)v;return 0; }
static uint8_t bridge_level(void *v) { (void)v;return 1; }
static int bridge_read(void *v,uint8_t address,uint8_t *out,unsigned size)
{
    struct bridge *b=v;
    if (address<88) { b->native_reads++;return -1; }
    /* sb_read is boolean, lean_sts.read returns byte COUNT. */
    return sb_read(&b->board.state,address,out,size) ? (int)size : -1;
}
static bool bridge_write(void *v,uint8_t address,const uint8_t *data,unsigned size,bool apply)
{
    struct bridge *b=v;
    assert(apply); /* AE REG_WRITE must have been rejected before this callback. */
    return sb_write(&b->board.state,address,data,size,b->parser.received_tick,true)==SB_OK;
}
static void bridge_init(struct bridge *b)
{
    struct lean_sts_io io={bridge_id,bridge_status,bridge_level,bridge_read,bridge_write,0,0,b};
    memset(b,0,sizeof(*b));prepare(&b->board);lean_sts_init(&b->parser,io,6000);
}
static unsigned wire_packet(uint8_t *out,uint8_t node,uint8_t op,const uint8_t *p,unsigned size)
{
    unsigned i,sum=node+size+2+op;
    out[0]=out[1]=255;out[2]=node;out[3]=(uint8_t)(size+2);out[4]=op;
    for(i=0;i<size;i++) { out[5+i]=p[i];sum+=p[i]; }
    out[5+size]=(uint8_t)~sum;return size+6;
}
static unsigned wire_feed(struct bridge *b,const uint8_t *packet,unsigned size)
{
    unsigned i;int complete=0;
    for(i=0;i<size;i++) {
        update_time(&b->board,b->board.now+60);
        if (lean_sts_feed(&b->parser,packet[i],b->board.now)) { assert(i==size-1);complete=1; }
    }
    return complete ? lean_sts_dispatch(&b->parser) : 0;
}
static unsigned wire_request(struct bridge *b,uint8_t node,uint8_t op,const uint8_t *p,unsigned size)
{
    uint8_t packet[128];unsigned length=wire_packet(packet,node,op,p,size);
    return wire_feed(b,packet,length);
}
static void native_reply(struct bridge *b,unsigned length,unsigned bytes,uint8_t error)
{
    unsigned sum=0,i;
    assert(length==bytes+6 && b->parser.tx[0]==255 && b->parser.tx[1]==255);
    assert(b->parser.tx[2]==1 && b->parser.tx[3]==bytes+2 && b->parser.tx[4]==error);
    for(i=2;i<length;i++)sum+=b->parser.tx[i];
    assert((sum&255)==255);
}

int main(void)
{
    struct bridge b;uint8_t params[88],q[84],packet[128],old[120];unsigned size,calls;
    uint32_t deadline;
    source_bank_unit_tests();
    bridge_init(&b);
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AD,40},2),40,0);
    hex("wire_descriptor",b.parser.tx,46);
    request(q,7);p16(q+34,1u<<3);q[71]=14;
    params[0]=SB_AE;memcpy(params+1,q,84);
    size=wire_packet(packet,1,3,params,85);assert(size==91);
    hex("wire_request",packet,size);
    native_reply(&b,wire_feed(&b,packet,size),0,0);
    assert(b.board.receives==1 && b.board.cycles==0);
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AF,120},2),120,0);
    hex("wire_first",b.parser.tx,126);
    assert(b.parser.tx[5+102]==0);
    request(q,8);p16(q+32,5);p16(q+36,0x8000);p16(q+40,0xffff);
    b.board.physical.applied_sequence=7;
    params[0]=SB_AE;memcpy(params+1,q,84);
    native_reply(&b,wire_request(&b,1,3,params,85),0,0);
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AF,120},2),120,0);
    hex("wire_second",b.parser.tx,126);memcpy(old,b.parser.tx+5,120);
    assert(b.parser.tx[5+102]==7 && b.board.receives==2 && b.board.cycles==1);
    deadline=b.board.state.deadline;calls=b.board.captures;
    native_reply(&b,wire_request(&b,1,3,params,85),0,0);
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AF,120},2),120,0);
    assert(!memcmp(old,b.parser.tx+5,120) && b.board.state.deadline==deadline && b.board.captures==calls);
    /* No extension via broadcast, staged write/action, or either sync opcode. */
    assert(!wire_request(&b,254,3,params,85));
    native_reply(&b,wire_request(&b,1,4,params,85),0,0x40);assert(!b.parser.has_staged);
    native_reply(&b,wire_request(&b,1,5,params,0),0,0);
    params[0]=SB_AE;params[1]=84;params[2]=1;memcpy(params+3,q,84);
    assert(!wire_request(&b,254,0x83,params,87));
    assert(!wire_request(&b,254,0x82,(uint8_t[]){SB_AF,120,1},3));
    assert(b.board.captures==calls && b.board.receives==2 && b.board.state.deadline==deadline);
    /* Wrong UID reaches AE validation but never reaches the source. */
    request(q,9);q[4]^=1;params[0]=SB_AE;memcpy(params+1,q,84);
    native_reply(&b,wire_request(&b,1,3,params,85),0,0x40);
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AF,120},2),120,0);
    assert(b.parser.tx[8]==SB_IDENTITY && b.board.receives==2);
    /* Invalid native read still waits its original slot width, never the
     * shorter six-byte error-frame width. Regression for 287671f. */
    native_reply(&b,wire_request(&b,254,0x82,(uint8_t[]){40,8,2,1},4),0,0x40);
    assert(b.parser.scheduled_reply && b.parser.slot==1 && b.parser.read_size==8 && b.native_reads==1);
    /* A checksum failure never admits the enclosed complete AE bytes. */
    request(q,9);params[0]=SB_AE;memcpy(params+1,q,84);
    size=wire_packet(packet,1,3,params,85);packet[size-1]^=1;
    assert(!wire_feed(&b,packet,size) && b.board.receives==2);
    puts("PASS actual native STS parser to source-bank dispatcher, AE84/AF120, admission, duplicate, checksum, read count and scheduled error slot");
    return 0;
}
