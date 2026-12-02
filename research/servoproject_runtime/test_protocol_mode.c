#include "protocol_mode.h"
#include "lean_sts.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

struct fixture {
    struct protocol_mode mode;
    struct lean_sts sts;
    uint8_t id,selected,uid[12];
    uint32_t generation;
    unsigned transitions,discarded;
    bool torque,owned,staged,flash,baud;
};
static uint8_t id(void *v) { return ((struct fixture *)v)->id; }
static uint32_t generation(void *v) { return ((struct fixture *)v)->generation; }
static bool quiet(void *v)
{
    struct fixture *f=v;
    return !f->torque&&!f->owned&&!f->staged&&!f->flash&&!f->baud;
}
static void transition(void *v,uint8_t target)
{
    struct fixture *f=v;
    assert(quiet(f));
    f->transitions++;f->discarded++;f->selected=target;
    /* This fixture models the board's synchronous parser/RX reset hook.
     * The real board arbiter and interrupt queue are NOT linked here. */
    f->sts.phase=f->sts.used=f->sts.left=0;
    f->sts.ready=f->sts.has_staged=false;
}
static uint8_t status(void *v) { (void)v;return 0; }
static uint8_t reply_level(void *v)
{ return ((struct fixture *)v)->mode.ack_required?1:0; }
static int read_bank(void *v,uint8_t a,uint8_t *out,unsigned n)
{
    struct fixture *f=v;
    return a==PM_BANK&&n==32&&protocol_mode_read(&f->mode,out)?32:-1;
}
static bool write_bank(void *v,uint8_t a,const uint8_t *p,unsigned n,bool apply)
{
    struct fixture *f=v;uint8_t out[32];
    if(a!=PM_BANK||!apply)return false;
    return protocol_mode_command(&f->mode,PM_STS,f->id,p,n,out)==PM_OK;
}
static void init(struct fixture *f,uint8_t node)
{
    memset(f,0,sizeof(*f));f->id=node;f->generation=19;
    for(unsigned i=0;i<12;i++)f->uid[i]=(uint8_t)(i+node);
    struct protocol_mode_io io={id,generation,quiet,transition,f};
    protocol_mode_init(&f->mode,f->uid,io);
    static const struct lean_sts_io sio={id,status,reply_level,read_bank,write_bank,0,0};
    lean_sts_init(&f->sts,&sio,f,300);
}
static void command(const struct fixture *f,uint8_t out[20],uint8_t action,uint8_t target,uint32_t nonce)
{
    out[0]=PM_ESCAPE;out[1]=1;out[2]=action;out[3]=target;
    memcpy(out+4,f->uid,12);
    for(unsigned i=0;i<4;i++)out[16+i]=(uint8_t)(nonce>>(8*i));
}
static uint32_t word(const uint8_t *p)
{ return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24; }
static unsigned transact(struct fixture *f,uint8_t node,uint8_t op,const uint8_t *data,unsigned n)
{
    uint8_t packet[128]={255,255,node,(uint8_t)(n+2),op};unsigned sum=node+n+2+op;
    assert(n+6<=sizeof packet);
    memcpy(packet+5,data,n);
    for(unsigned i=0;i<n;i++)sum+=data[i];
    packet[n+5]=(uint8_t)~sum;
    bool ready=false;
    for(unsigned i=0;i<n+6;i++)ready=lean_sts_feed(&f->sts,packet[i],1000+i*10);
    return ready?lean_sts_dispatch(&f->sts):0;
}
static unsigned switch_sts(struct fixture *f,uint8_t target,uint32_t nonce)
{
    uint8_t data[21]={PM_BANK};command(f,data+1,1,target,nonce);
    return transact(f,f->id,3,data,sizeof data);
}
static void tc(struct fixture *f)
{ lean_sts_after_tx(&f->sts);protocol_mode_after_tx(&f->mode); }

static void ack_and_loss(void)
{
    struct fixture f;uint8_t body[20],out[32];init(&f,1);
    assert(protocol_mode_read(&f.mode,out)&&!memcmp(out,"WM\1",3));
    assert(out[4]==PM_STS&&out[5]==PM_NONE&&word(out+24)==0&&word(out+28)==19);
    assert(switch_sts(&f,PM_SOURCE,0x89abcdef)==6); /* forced despite reply level0 */
    assert(f.sts.tx[2]==1&&!f.sts.tx[4]);
    assert(f.mode.mode==PM_STS&&f.mode.pending==PM_SOURCE&&!f.transitions);
    assert(protocol_mode_read(&f.mode,out)&&out[5]==PM_SOURCE);
    assert((out[6]&PM_PENDING)&&!(out[6]&PM_CAN_SWITCH));
    /* Lost ACK means host did not receive it, not that TC failed to occur. */
    tc(&f);assert(f.mode.mode==PM_SOURCE&&f.selected==PM_SOURCE&&f.transitions==1);
    assert(!f.mode.ack_required&&!protocol_mode_read(&f.mode,out));
    command(&f,body,0,PM_STS,42); /* query target has no switching effect */
    assert(protocol_mode_command(&f.mode,PM_SOURCE,1,body,20,out)==PM_OK);
    assert(out[4]==PM_SOURCE&&out[5]==PM_NONE&&(out[6]&PM_COMMITTED));
    assert(word(out+20)==42&&word(out+24)==0x89abcdef&&word(out+28)==19);
    assert(!memcmp(out+8,f.uid,12));tc(&f);assert(f.transitions==1);
    command(&f,body,1,PM_SOURCE,0x89abcdef);
    assert(protocol_mode_command(&f.mode,PM_SOURCE,1,body,20,out)==PM_OK);
    tc(&f);assert(f.transitions==1); /* duplicate never resets or reenables */
    body[3]=PM_STS;
    assert(protocol_mode_command(&f.mode,PM_SOURCE,1,body,20,out)==PM_NONCE);
    tc(&f);assert(f.transitions==1);
    command(&f,body,1,PM_STS,43);
    assert(protocol_mode_command(&f.mode,PM_SOURCE,1,body,20,out)==PM_OK);
    assert(out[4]==PM_SOURCE&&out[5]==PM_STS&&f.transitions==1);
    tc(&f);assert(f.mode.mode==PM_STS&&f.transitions==2);
    /* Lost source ACK is reconciled with a native READ, no repeated switch. */
    assert(transact(&f,1,2,(uint8_t[]){PM_BANK,32},2)==38);
    assert(f.sts.tx[9]==PM_STS&&word(f.sts.tx+29)==43);
    tc(&f);assert(f.transitions==2);
    /* Boot forgets transaction state and returns to STS, never infers a mode. */
    init(&f,1);assert(f.mode.mode==PM_STS&&!f.mode.last_nonce&&!f.mode.committed);
}
static void blockers_and_validation(void)
{
    struct fixture f;uint8_t body[21],out[32];init(&f,1);
    bool *blocks[]={&f.torque,&f.owned,&f.staged,&f.flash,&f.baud};
    for(unsigned i=0;i<sizeof blocks/sizeof blocks[0];i++) {
        *blocks[i]=true;assert(switch_sts(&f,PM_SOURCE,i+1)==6&&f.sts.tx[4]==0x40);
        assert(!f.mode.last_nonce&&f.mode.pending==PM_NONE);tc(&f);*blocks[i]=false;
    }
    assert(switch_sts(&f,PM_SOURCE,10)==6);
    f.owned=true;tc(&f); /* ownership changed before ACK's last stop bit */
    assert(f.mode.mode==PM_STS&&!f.transitions&&f.mode.last_result==PM_BUSY);
    assert(protocol_mode_read(&f.mode,out)&&out[3]==PM_BUSY&&word(out+24)==10);
    f.owned=false;
    assert(switch_sts(&f,PM_SOURCE,10)==6&&f.sts.tx[4]==0x40);tc(&f);
    assert(!f.transitions); /* same failed accepted transaction cannot rearm */
    command(&f,body,1,PM_SOURCE,11);
    for(unsigned n=0;n<20;n++)assert(protocol_mode_command(&f.mode,PM_STS,1,body,n,out)==PM_PACKET);
    body[20]=0;assert(protocol_mode_command(&f.mode,PM_STS,1,body,21,out)==PM_PACKET);
    body[0]=0;assert(protocol_mode_command(&f.mode,PM_STS,1,body,20,out)==PM_PACKET);body[0]=PM_ESCAPE;
    body[1]=2;assert(protocol_mode_command(&f.mode,PM_STS,1,body,20,out)==PM_PACKET);body[1]=1;
    body[2]=2;assert(protocol_mode_command(&f.mode,PM_STS,1,body,20,out)==PM_PACKET);body[2]=1;
    body[3]=2;assert(protocol_mode_command(&f.mode,PM_STS,1,body,20,out)==PM_PACKET);body[3]=PM_SOURCE;
    body[4]^=1;assert(protocol_mode_command(&f.mode,PM_STS,1,body,20,out)==PM_UID);body[4]^=1;
    memset(body+16,0,4);assert(protocol_mode_command(&f.mode,PM_STS,1,body,20,out)==PM_NONCE);
    assert(f.mode.last_nonce==10&&!f.transitions);
    f.id=0;assert(protocol_mode_command(&f.mode,PM_STS,0,body,20,out)==-1);
    f.id=254;assert(protocol_mode_command(&f.mode,PM_STS,254,body,20,out)==-1);
}
static void isolation_and_pending(void)
{
    struct fixture a,b;uint8_t body[20],out[32];init(&a,1);init(&b,2);
    command(&a,body,1,PM_SOURCE,1);
    assert(protocol_mode_command(&b.mode,PM_STS,1,body,20,out)==-1&&!b.mode.ack_required);
    assert(protocol_mode_command(&a.mode,PM_SOURCE,1,body,20,out)==-1&&!a.mode.ack_required);
    assert(switch_sts(&a,PM_SOURCE,1)==6);
    command(&a,body,1,PM_STS,2);
    assert(protocol_mode_command(&a.mode,PM_STS,1,body,20,out)==PM_BUSY);
    tc(&a);assert(a.transitions==1&&!b.transitions);
    assert(protocol_mode_command(&a.mode,PM_STS,1,body,20,out)==-1);
    command(&b,body,1,PM_STS,3); /* same-mode accepted transaction, no reset */
    assert(protocol_mode_command(&b.mode,PM_STS,2,body,20,out)==PM_OK);
    tc(&b);assert(!b.transitions&&b.mode.committed&&b.mode.last_nonce==3);
    /* Mode extension is not admitted through native staged/broadcast writes. */
    uint8_t data[21]={PM_BANK};command(&b,data+1,1,PM_SOURCE,4);
    assert(transact(&b,2,4,data,21)==0&&!b.mode.ack_required&&!b.sts.has_staged);
    assert(transact(&b,254,3,data,21)==0&&!b.mode.ack_required);
    assert(!b.transitions&&b.mode.pending==PM_NONE);
}
int main(void)
{
    ack_and_loss();blockers_and_validation();isolation_and_pending();
    puts("PASS old-wire forced ACK / TC transition, lost-ACK query, nonce idempotency, released/staged/owner guards, UID/length/mode isolation, reset STS");
    return 0;
}
