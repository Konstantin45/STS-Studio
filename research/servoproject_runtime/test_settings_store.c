#include "settings_store.h"
#include "lean_registers.h"
#include "lean_sts.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

struct fixture {
    uint8_t before[2],page[NS_PAGE_BYTES],after[2];
    struct ns_store store;
    struct lean_registers native;
    struct lean_sts parser;
    bool held,powered,owned,torque,recovery,lost_marker;
    int cut;
    unsigned steps,erases,applies,baud_changes;
    uint8_t baud;
};
static bool enter(void *v){struct fixture *f=v;if(!f->powered||f->held||f->owned||f->torque)return false;f->held=true;return true;}
static bool quiescent(void *v){struct fixture *f=v;return f->held&&f->powered&&!f->owned&&!f->torque;}
static bool advance(struct fixture *f)
{f->steps++;if(f->cut>=0&&f->steps==(unsigned)f->cut){f->powered=false;f->held=false;return false;}return true;}
static bool erase(void *v)
{
    struct fixture *f=v;assert(quiescent(f));f->erases++;
    if(f->cut==0){f->powered=false;f->held=false;return false;}
    for(unsigned i=0;i<NS_PAGE_BYTES;i+=2){f->page[i]=f->page[i+1]=255;if(!advance(f))return false;}
    return true;
}
static bool program(void *v,unsigned offset,const void *data,unsigned count)
{
    struct fixture *f=v;const uint8_t *p=data;assert(quiescent(f));
    assert(!(offset&1)&&!(count&1)&&offset+count<=NS_PAGE_BYTES);
    if(f->cut==0){f->powered=false;f->held=false;return false;}
    for(unsigned i=0;i<count;i+=2){
        assert((f->page[offset+i]&p[i])==p[i]&&(f->page[offset+i+1]&p[i+1])==p[i+1]);
        f->page[offset+i]=p[i];f->page[offset+i+1]=p[i+1];if(!advance(f))return false;
    }
    if(f->lost_marker&&offset==0&&count==2&&p[0]==0x53&&p[1]==0x6e)return false;
    return true;
}
static void finish(void *v,bool valid){struct fixture *f=v;f->held=false;f->recovery=!valid;f->torque=false;}
static bool released(void *v){return !((struct fixture *)v)->torque;}
static bool owned(void *v){return ((struct fixture *)v)->owned;}
static bool snapshot(void *v,uint8_t status[22],uint8_t *torque)
{struct fixture *f=v;memset(status,0,22);*torque=f->torque;return true;}
static bool validate(void *v,const uint8_t *p,unsigned a,unsigned n,unsigned kind)
{(void)v;(void)p;(void)a;(void)n;(void)kind;return true;}
static void apply(void *v,const uint8_t *p,unsigned a,unsigned n,unsigned kind)
{struct fixture *f=v;(void)a;(void)n;f->applies++;if(kind&LR_CONTROL)f->torque=p[40];}
static bool persist(void *v,const uint8_t p[49]){return ns_store_write(&((struct fixture *)v)->store,p);}
static void release(void *v){struct fixture *f=v;f->torque=false;}
static void baud(void *v,uint8_t index){struct fixture *f=v;f->baud=index;f->baud_changes++;}
static void boot(struct fixture *f)
{
    f->held=f->owned=f->torque=false;f->powered=true;f->cut=-1;f->steps=0;
    struct ns_store_io io={enter,quiescent,erase,program,finish,f};
    ns_store_boot(&f->store,f->page,io);
    static const struct lean_register_io native={released,owned,snapshot,validate,apply,persist,release,baud};
    assert(lean_registers_boot(&f->native,&f->store,&native,f));f->baud=f->native.regs[6];
    static const struct lean_sts_io parser={.id=lean_registers_id,.status=lean_registers_status,.reply_level=lean_registers_reply_level,
        .read=lean_registers_read,.write=lean_registers_write,.pending=lean_registers_pending};
    lean_sts_init(&f->parser,&parser,&f->native,6000);
}
static void init(struct fixture *f)
{memset(f,0,sizeof *f);memset(f->page,255,sizeof f->page);memset(f->before,0x35,2);memset(f->after,0x53,2);boot(f);}
static void guards(struct fixture *f)
{assert(f->before[0]==0x35&&f->before[1]==0x35&&f->after[0]==0x53&&f->after[1]==0x53);}
static void primary(struct fixture *f,uint8_t out[49],uint8_t value)
{lean_registers_encode(out,f->native.regs);out[21]=value;}
static unsigned transact(struct fixture *f,uint8_t node,uint8_t op,const uint8_t *data,unsigned n)
{
    uint8_t wire[128]={255,255,node,(uint8_t)(n+2),op};unsigned sum=node+n+2+op;
    for(unsigned i=0;i<n;i++){wire[5+i]=data[i];sum+=data[i];}wire[5+n]=(uint8_t)~sum;
    for(unsigned i=0;i<n+6;i++)(void)lean_sts_feed(&f->parser,wire[i],i*60);
    return lean_sts_dispatch(&f->parser);
}
static void cuts(void)
{
    unsigned tested=0;
    for(unsigned count=0;count<=1;count++){
        struct fixture seed;init(&seed);uint8_t proposed[49],old[49];
        for(unsigned i=0;i<count;i++){primary(&seed,proposed,(uint8_t)(i+1));assert(ns_store_write(&seed.store,proposed));}
        bool prior=ns_store_read(&seed.store,old);primary(&seed,proposed,99);
        unsigned operations=1+512+31+1;
        for(unsigned cut=0;cut<=operations;cut++){
            struct fixture f;init(&f);memcpy(f.page,seed.page,1024);boot(&f);f.cut=(int)cut;
            (void)ns_store_write(&f.store,proposed);guards(&f);boot(&f);
            uint8_t actual[49];bool good=ns_store_read(&f.store,actual);
            if(cut==operations){assert(good&&!memcmp(actual,proposed,49));}
            else if(!cut){assert(good==prior);if(good)assert(!memcmp(actual,old,49));}
            else assert(!good);
            if(!good){assert(f.native.recovered_settings&&f.native.regs[5]==1&&f.baud==0&&!f.torque);}
            assert(!f.torque);tested++;
        }
    }
    printf("PASS %u halfword interruption positions for blank/existing single-record replacement\n",tested);
}
static void standard_recovery_and_ack(void)
{
    struct fixture f;init(&f);uint8_t p[49];
    assert(f.native.recovered_settings&&f.recovery&&f.native.regs[55]==1);
    assert(transact(&f,1,1,0,0)==6&&!f.parser.tx[4]); /* normal PING */
    assert(transact(&f,1,2,(uint8_t[]){5,2},2)==8&&f.parser.tx[5]==1&&f.parser.tx[6]==0);
    assert(transact(&f,1,3,(uint8_t[]){5,2},2)==6&&f.parser.tx[4]); /* still locked */
    assert(transact(&f,1,3,(uint8_t[]){55,0},2)==6&&!f.parser.tx[4]);
    /* A same-value normal persistent write must still establish blank storage. */
    assert(transact(&f,1,3,(uint8_t[]){5,1},2)==6&&!f.parser.tx[4]);
    assert(!f.native.recovered_settings&&ns_store_read(&f.store,p)&&p[5]==1);
    assert(transact(&f,1,3,(uint8_t[]){5,9},2)==6&&f.parser.tx[2]==1&&!f.parser.tx[4]);
    assert(f.native.regs[5]==9);f.lost_marker=true;
    assert(transact(&f,9,3,(uint8_t[]){6,2},2)==6&&!f.parser.tx[4]&&f.baud==0);
    lean_sts_after_tx(&f.parser);lean_registers_after_tx(&f.native);assert(f.baud==2);
    f.lost_marker=false;boot(&f);assert(f.native.regs[5]==9&&f.baud==2&&!f.native.recovered_settings&&!f.torque);
    /* Invalidate then interrupt at the end of erase; no old-record fallback. */
    primary(&f,p,77);f.cut=513;f.steps=0;assert(!ns_store_write(&f.store,p));boot(&f);
    assert(f.native.recovered_settings&&f.native.regs[5]==1&&f.baud==0&&!f.torque);
    assert(transact(&f,1,1,0,0)==6&&!f.parser.tx[4]);
    assert(transact(&f,1,3,(uint8_t[]){55,0},2)==6&&!f.parser.tx[4]);
    assert(transact(&f,1,3,(uint8_t[]){5,12},2)==6&&f.parser.tx[2]==1&&!f.parser.tx[4]);
    boot(&f);assert(f.native.regs[5]==12&&f.baud==0&&!f.native.recovered_settings);guards(&f);
    puts("PASS blank/erased boot -> native PING/READ/unlock/WRITE -> verified reboot, old-ID ACK and deferred baud");
}
static void ownership_failure_and_idempotence(void)
{
    struct fixture f;init(&f);uint8_t p[49],before[88],page[1024];primary(&f,p,1);
    assert(ns_store_write(&f.store,p));unsigned steps=f.steps;assert(ns_store_write(&f.store,p)&&f.steps==steps);
    f.owned=true;p[21]=2;assert(!ns_store_write(&f.store,p));f.owned=false;f.torque=true;assert(!ns_store_write(&f.store,p));f.torque=false;
    boot(&f);assert(transact(&f,1,3,(uint8_t[]){55,0},2)==6);memcpy(before,f.native.regs,88);memcpy(page,f.page,1024);
    f.cut=3;assert(transact(&f,1,3,(uint8_t[]){21,2},2)==6&&f.parser.tx[4]);assert(!memcmp(before,f.native.regs,88));
    boot(&f);assert(f.native.recovered_settings&&f.native.regs[21]==0);assert(memcmp(page,f.page,1024));
    f.owned=true;assert(transact(&f,1,3,(uint8_t[]){40,0},2)==6&&!f.parser.tx[4]);
    f.owned=false;guards(&f);
    /* CRC-valid bytes still pass native settings validation at boot. */
    primary(&f,p,1);p[5]=255;assert(ns_store_write(&f.store,p));boot(&f);
    assert(f.native.recovered_settings&&f.native.regs[5]==1&&f.baud==0&&!f.torque);
    puts("PASS source ownership/released-only Flash, failed persist keeps RAM, idempotence and unconditional STOP");
}
static void retry_same_ram_value_after_failed_persist(void)
{
    struct fixture f;init(&f);uint8_t p[49];primary(&f,p,1);
    assert(ns_store_write(&f.store,p));boot(&f);
    assert(transact(&f,1,3,(uint8_t[]){55,0},2)==6&&!f.parser.tx[4]);
    f.cut=3;
    assert(transact(&f,1,3,(uint8_t[]){21,2},2)==6&&f.parser.tx[4]);
    assert(f.native.regs[21]==1&&f.native.recovered_settings&&!ns_store_read(&f.store,p));
    /* The driver may fail without an MCU reset: retain the native RAM bank. */
    f.powered=true;f.held=false;f.cut=-1;unsigned erases=f.erases;
    assert(transact(&f,1,3,(uint8_t[]){21,1},2)==6&&!f.parser.tx[4]);
    assert(f.erases==erases+1&&!f.native.recovered_settings&&ns_store_read(&f.store,p)&&p[21]==1);
    boot(&f);assert(f.native.regs[21]==1&&!f.native.recovered_settings&&!f.torque);guards(&f);
    puts("PASS failed persist -> same RAM value retry without reboot repairs the invalid single record");
}
int main(void){cuts();standard_recovery_and_ack();ownership_failure_and_idempotence();retry_same_ram_value_after_failed_persist();return 0;}
