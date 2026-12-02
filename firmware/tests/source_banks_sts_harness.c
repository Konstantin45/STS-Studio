/* Actual lean native parser -> C source dispatcher -> framed native reply. */
#define main source_bank_unit_tests
#include "source_banks_harness.c"
#undef main
#include "../reference/source_banks_sts.h"

struct bridge {
    struct board board;
    struct lean_sts parser;
    struct lean_registers native;
    struct sb_sts_router router;
    unsigned native_reads,native_applies,native_saves;
    bool fail_native_read;
};
static unsigned arm_calls;
static bool arm_extension(uint8_t address,const uint8_t *data,unsigned size)
{
    if(address!=0xa4 || size!=54 || memcmp(data,"ARM1",4))return false;
    ++arm_calls;return true;
}
static bool native_released(void *v) { return ((struct bridge *)v)->board.physical.released; }
static bool native_owned(void *v)
{
    struct bridge *b=v;
    return b->board.state.ready&&!b->board.state.stopped;
}
static bool native_snapshot(void *v,uint8_t out[22],uint8_t *torque)
{
    struct bridge *b=v;b->native_reads++;
    if(b->fail_native_read)return false;
    memset(out,0,22);*torque=!b->board.physical.released;return true;
}
static bool native_validate(void *v,const uint8_t *candidate,unsigned a,unsigned n,unsigned kind)
{ (void)v;(void)candidate;(void)a;(void)n;(void)kind;return true; }
static void native_apply(void *v,const uint8_t *candidate,unsigned a,unsigned n,unsigned kind)
{
    struct bridge *b=v;(void)a;(void)n;(void)kind;b->native_applies++;
    b->board.physical.released=!candidate[40];
}
static bool native_persist(void *v,const uint8_t p[49])
{ struct bridge *b=v;(void)p;b->native_saves++;return true; }
static void native_release(void *v)
{
    struct bridge *b=v;
    /* Board owner unifies urgent native STOP with the source session. */
    b->board.physical.board_faults=SB_F_RELEASE;
    b->board.physical.physical_pwm=0;b->board.physical.released=1;
    sb_stop(&b->board.state);
}
static void bridge_init(struct bridge *b)
{
    uint8_t payload[49]={0};
    memset(b,0,sizeof(*b));prepare(&b->board);
    payload[0]=3;payload[3]=9;payload[4]=3;payload[5]=1;payload[6]=0;payload[8]=1;
    payload[11]=255;payload[12]=15;payload[16]=232;payload[17]=3;
    static const struct lean_register_io io={native_released,native_owned,native_snapshot,native_validate,
        native_apply,native_persist,native_release};
    assert(lean_registers_init(&b->native,payload,&io,b));
    sb_sts_init(&b->router,&b->board.state,&b->native,&b->parser,6000,0);
    b->router.extension_write=arm_extension;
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
    assert(length==bytes+6 && length<=sizeof b->parser.tx && b->parser.tx[0]==255 && b->parser.tx[1]==255);
    assert(b->parser.tx[2]==1 && b->parser.tx[3]==bytes+2 && b->parser.tx[4]==error);
    for(i=2;i<length;i++)sum+=b->parser.tx[i];
    assert((sum&255)==255);
}
static void rejected_receipt(struct bridge *b,unsigned length,enum sb_result result)
{
    native_reply(b,length,120,0);
    assert(b->parser.read_size==120 && !memcmp(b->parser.tx+5,"SR\1",3));
    assert(b->parser.tx[8]==result);
}

int main(void)
{
    struct bridge b;uint8_t params[88],q[84],packet[128],old[120];unsigned size,calls;
    uint32_t deadline;unsigned receives,cycles;
    source_bank_unit_tests();
    bridge_init(&b);
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AD,40},2),40,0);
    assert(b.parser.tx[5+36]==39 && b.parser.tx[5+37]==0 && b.parser.tx[5+38]==0 && b.parser.tx[5+39]==0);
    assert(!(b.parser.tx[5+36]&(SB_CAP_TIMED_REFERENCE|SB_CAP_GROUP_REFERENCE)));
    hex("wire_descriptor",b.parser.tx,46);
    memset(params,0,55);params[0]=0xa4;memcpy(params+1,"ARM1",4);
    native_reply(&b,wire_request(&b,1,3,params,55),0,0);
    assert(arm_calls==1 && b.parser.read_size==0);
    native_reply(&b,wire_request(&b,1,1,params,0),0,0);
    request(q,7);p16(q+34,1u<<3);q[71]=14;
    params[0]=SB_AE;memcpy(params+1,q,84);
    size=wire_packet(packet,1,3,params,85);assert(size==91);
    hex("wire_request",packet,size);
    b.parser.tx[126]=0xa5;b.parser.tx[127]=0x5a;
    native_reply(&b,wire_feed(&b,packet,size),120,0);
    assert(b.parser.read_size==120 && !b.parser.scheduled_reply);
    assert(b.parser.tx[126]==0xa5 && b.parser.tx[127]==0x5a);
    hex("wire_inline_first",b.parser.tx,126);memcpy(old,b.parser.tx+5,120);
    deadline=b.board.state.deadline;calls=b.board.captures;
    assert(b.board.receives==1 && b.board.cycles==0);
    assert(!lean_sts_dispatch(&b.parser)); /* There is no second standalone ACK. */
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AF,120},2),120,0);
    assert(!memcmp(old,b.parser.tx+5,120) && b.board.state.deadline==deadline && b.board.captures==calls);
    assert(b.board.receives==1 && b.board.cycles==0);
    hex("wire_first",b.parser.tx,126);
    assert(b.parser.tx[5+102]==0);
    request(q,8);p16(q+32,5);p16(q+36,0x8000);p16(q+40,0xffff);
    b.board.physical.applied_sequence=7;
    params[0]=SB_AE;memcpy(params+1,q,84);
    native_reply(&b,wire_request(&b,1,3,params,85),120,0);
    hex("wire_inline_second",b.parser.tx,126);memcpy(old,b.parser.tx+5,120);
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AF,120},2),120,0);
    assert(!memcmp(old,b.parser.tx+5,120));
    hex("wire_second",b.parser.tx,126);memcpy(old,b.parser.tx+5,120);
    assert(b.parser.tx[5+102]==7 && b.board.receives==2 && b.board.cycles==1);
    deadline=b.board.state.deadline;calls=b.board.captures;
    receives=b.board.receives;cycles=b.board.cycles;
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AF,120},2),120,0);
    assert(!memcmp(old,b.parser.tx+5,120) && b.board.state.deadline==deadline && b.board.captures==calls);
    assert(b.board.receives==receives && b.board.cycles==cycles);
    rejected_receipt(&b,wire_request(&b,1,3,params,85),SB_SEQUENCE);
    memcpy(old,b.parser.tx+5,120);
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AF,120},2),120,0);
    assert(!memcmp(old,b.parser.tx+5,120));
    assert(b.parser.tx[8]==SB_SEQUENCE&&b.board.captures==calls&&b.board.state.deadline==deadline);
    /* No extension via broadcast, staged write/action, or either sync opcode. */
    assert(!wire_request(&b,254,3,params,85));
    native_reply(&b,wire_request(&b,1,4,params,85),0,0x40);assert(!b.parser.has_staged);
    native_reply(&b,wire_request(&b,1,5,params,0),0,0);
    params[0]=SB_AE;params[1]=84;params[2]=1;memcpy(params+3,q,84);
    assert(!wire_request(&b,254,0x83,params,87));
    assert(!wire_request(&b,254,0x82,(uint8_t[]){SB_AF,120,1},3));
    assert(b.board.captures==calls && b.board.receives==2 && b.board.state.deadline==deadline);
    /* An admitted AE carries its SR rejection; parser-level errors stay short. */
    request(q,9);params[0]=SB_AE;memcpy(params+1,q,84);
    rejected_receipt(&b,wire_request(&b,1,3,params,84),SB_PACKET);
    assert(b.board.receives==2 && b.board.captures==calls && b.board.state.deadline==deadline);
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AF,121},2),0,0x40);
    /* Wrong UID reaches AE validation but never reaches the source. */
    request(q,9);q[4]^=1;params[0]=SB_AE;memcpy(params+1,q,84);
    rejected_receipt(&b,wire_request(&b,1,3,params,85),SB_IDENTITY);
    memcpy(old,b.parser.tx+5,120);
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AF,120},2),120,0);
    assert(!memcmp(old,b.parser.tx+5,120));
    assert(b.parser.tx[8]==SB_IDENTITY && b.board.receives==2);
    /* Invalid native read still waits its original slot width, never the
     * shorter six-byte error-frame width. Regression for 287671f. */
    b.fail_native_read=true;unsigned reads=b.native_reads;
    native_reply(&b,wire_request(&b,254,0x82,(uint8_t[]){40,8,2,1},4),0,0x40);
    assert(b.parser.scheduled_reply && b.parser.slot==1 && b.parser.read_size==8 && b.native_reads>reads);
    b.fail_native_read=false;
    /* A checksum failure never admits the enclosed complete AE bytes. */
    request(q,9);params[0]=SB_AE;memcpy(params+1,q,84);
    size=wire_packet(packet,1,3,params,85);packet[size-1]^=1;
    assert(!wire_feed(&b,packet,size) && b.board.receives==2);
    /* No AC mode switch or raw source escape; both are unreachable. */
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){0xac,32},2),0,0x40);
    memset(params,0,21);params[0]=0xac;params[1]=0x3f;params[2]=1;
    native_reply(&b,wire_request(&b,1,3,params,21),0,0x40);
    assert(b.board.receives==2&&b.board.captures==calls);
    /* One parser transaction loads all three signed reference words. */
    request(q,9);p16(q+32,7);p16(q+36,0x8000);p16(q+38,0x7fff);p16(q+40,0xffff);
    params[0]=SB_AE;memcpy(params+1,q,84);
    native_reply(&b,wire_request(&b,1,3,params,85),120,0);
    assert(b.board.receives==3&&b.board.write_int==7);
    assert(b.board.ints[0]==0x8000&&b.board.ints[1]==0x7fff&&b.board.ints[2]==0xffff);
    assert(!b.native_applies&&!b.native_saves);
    /* Native targets cannot steal source ownership. Urgent STOP remains valid
     * and its board callback terminates the source lease before next output. */
    native_reply(&b,wire_request(&b,1,3,(uint8_t[]){42,1,0},3),0,0x40);
    native_reply(&b,wire_request(&b,1,3,(uint8_t[]){40,0},2),0,0);
    assert(b.board.state.stopped&&!b.board.state.leased&&b.board.physical.released);
    assert(!sb_output_cap_now(&b.board.state));
    calls=b.board.captures;receives=b.board.receives;deadline=b.board.state.deadline;
    request(q,10);params[0]=SB_AE;memcpy(params+1,q,84);
    rejected_receipt(&b,wire_request(&b,1,3,params,85),SB_INACTIVE);
    assert(b.board.state.faults&SB_F_RELEASE);
    assert(!memcmp(b.parser.tx+17,&b.board.state.faults,4));
    assert(b.board.captures==calls && b.board.receives==receives && b.board.state.deadline==deadline);
    memcpy(old,b.parser.tx+5,120);
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AF,120},2),120,0);
    assert(!memcmp(old,b.parser.tx+5,120));
    /* Ordinary writes remain addressed; the application baud is fixed. */
    bridge_init(&b);memset(&b.board.state,0,sizeof(b.board.state));
    sb_sts_init(&b.router,&b.board.state,&b.native,&b.parser,6000,0);
    native_reply(&b,wire_request(&b,1,2,(uint8_t[]){SB_AD,40},2),0,0x40);
    native_reply(&b,wire_request(&b,1,3,params,85),0,0x40);
    assert(!b.board.state.ready); /* parser setup grants no implicit session */
    native_reply(&b,wire_request(&b,1,1,params,0),0,0);
    native_reply(&b,wire_request(&b,1,8,params,0),0,0x40);
    assert(!b.parser.reset_after_tx);
    native_reply(&b,wire_request(&b,1,3,(uint8_t[]){55,0},2),0,0);
    native_reply(&b,wire_request(&b,1,3,(uint8_t[]){6,2},2),0,0x40);
    sb_sts_after_tx(&b.router);assert(!b.native_saves&&!b.native.regs[6]);
    native_reply(&b,wire_request(&b,1,3,(uint8_t[]){6,0},2),0,0);
    assert(!b.native_saves);
    puts("PASS actual native STS parser/router: AD39, one AE84/receipt120 reply, identical archival AF, native/ARM ACK, admission and packet bounds");
    return 0;
}
