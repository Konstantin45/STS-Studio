#include "lean_registers.h"
#include "lean_sts.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

struct fixture {
    struct lean_registers table;
    uint8_t payload[49],status[22],last[88],torque;
    unsigned saves,applies,stops,validations,last_kind;
    bool owned,fail_read,fail_save,reject;
};
static bool released(void *v) { return !((struct fixture *)v)->torque; }
static bool owned(void *v) { return ((struct fixture *)v)->owned; }
static bool snapshot(void *v,uint8_t status[22],uint8_t *torque)
{
    struct fixture *f=v;if(f->fail_read)return false;
    memcpy(status,f->status,22);*torque=f->torque;return true;
}
static bool validate(void *v,const uint8_t *p,unsigned a,unsigned n,unsigned kind)
{
    struct fixture *f=v;f->validations++;(void)a;(void)n;
    if(f->reject)return false;
    /* A deliberate source-adapter policy for this fixture: only position
     * mode has been implemented. Transport never pretends other modes work. */
    if((kind&LR_CONTROL)&&p[40]&&(p[33]||((unsigned)p[42]+256u*p[43]>4095)))return false;
    return true;
}
static void apply(void *v,const uint8_t *p,unsigned a,unsigned n,unsigned kind)
{
    struct fixture *f=v;(void)a;(void)n;f->applies++;f->last_kind=kind;
    memcpy(f->last,p,88);if(kind&LR_CONTROL)f->torque=p[40];
}
static bool persist(void *v,const uint8_t primary[49])
{
    struct fixture *f=v;f->saves++;if(f->fail_save)return false;
    memcpy(f->payload,primary,49);return true;
}
static void stop(void *v) { struct fixture *f=v;f->stops++;f->torque=0;f->owned=false; }
static void init(struct fixture *f)
{
    uint8_t regs[88]={0};memset(f,0,sizeof(*f));memset(f->payload,0xa5,sizeof(f->payload));
    regs[0]=3;regs[1]=10;regs[3]=9;regs[4]=3;regs[5]=1;regs[6]=0;regs[7]=2;regs[8]=1;
    regs[11]=255;regs[12]=15;regs[16]=232;regs[17]=3;regs[30]=1;regs[31]=85;
    for(unsigned i=78;i<87;i++)regs[i]=(uint8_t)(i+1);
    lean_registers_encode(f->payload,regs);
    static const struct lean_register_io io={released,owned,snapshot,validate,apply,persist,stop};
    assert(lean_registers_init(&f->table,f->payload,&io,f));
}
static bool write_bytes(struct fixture *f,uint8_t a,const uint8_t *p,unsigned n)
{return lean_registers_write(&f->table,a,p,n,true);}
static bool one(struct fixture *f,uint8_t a,uint8_t value) { return write_bytes(f,a,&value,1); }

static void codec_and_permissions(void)
{
    struct fixture f;uint8_t regs[88],out[88];init(&f);
    assert(lean_registers_decode(regs,f.payload));
    for(unsigned i=0;i<40;i++)assert(regs[i]==f.payload[i]);
    for(unsigned i=78;i<87;i++)assert(regs[i]==f.payload[40+i-78]);
    assert(regs[40]==0&&regs[55]==1&&regs[48]==232&&regs[49]==3);
    assert(!one(&f,5,2)); /* locked persistent identity */
    assert(one(&f,55,0));
    for(unsigned a=0;a<88;a++) {
        if(a<5||(a>=56&&a<78)||a==87)assert(!one(&f,(uint8_t)a,1));
    }
    assert(!write_bytes(&f,77,(uint8_t[]){0,0},2));assert(!f.saves);
    assert(one(&f,78,7));assert(f.saves==1&&f.payload[40]==7);
    assert(one(&f,78,7));assert(f.saves==1); /* idempotent no flash */
    assert(lean_registers_read(&f.table,0,out,87)==87);
    assert(lean_registers_read(&f.table,86,out,2)<0);assert(lean_registers_read(&f.table,87,out,1)<0);
    f.payload[0]=255;assert(!lean_registers_decode(regs,f.payload));
    memset(f.payload,255,49);assert(!lean_registers_decode(regs,f.payload));
}

static void validation_and_controls(void)
{
    struct fixture f;uint8_t unchanged[88];init(&f);assert(one(&f,55,0));
    memcpy(unchanged,f.table.regs,88);
    assert(!one(&f,5,254));assert(!one(&f,6,8));
    assert(!write_bytes(&f,9,(uint8_t[]){255,15},2));
    assert(!write_bytes(&f,16,(uint8_t[]){233,3},2));
    assert(!one(&f,33,5));assert(!one(&f,55,2));assert(!one(&f,40,128));
    assert(!memcmp(unchanged,f.table.regs,88));assert(!f.saves);
    f.fail_save=true;assert(!one(&f,21,8));assert(f.table.regs[21]==0&&f.payload[21]==0);
    f.fail_save=false;f.reject=true;assert(!one(&f,21,8));assert(f.saves==1);f.reject=false;
    /* A mixed configuration/enable write is rejected before the board callback,
     * even while current torque is zero, for immediate and staged requests. */
    unsigned validations=f.validations;
    assert(!lean_registers_write(&f.table,39,(uint8_t[]){0,1},2,false));
    assert(!write_bytes(&f,39,(uint8_t[]){0,1},2));
    assert(f.validations==validations&&!f.torque&&!f.table.regs[40]);
    /* Runtime commands pass exact raw native bytes to the source adapter. */
    assert(write_bytes(&f,41,(uint8_t[]){12,0xdf,9,0,0,64,0},7));
    assert(f.last_kind==LR_CONTROL&&f.last[41]==12&&f.last[42]==0xdf&&f.last[43]==9&&f.last[46]==64);
    assert(one(&f,40,1)&&f.torque);
    validations=f.validations;
    assert(!one(&f,21,8));assert(!one(&f,55,1)); /* configuration only released */
    assert(f.validations==validations);
    assert(write_bytes(&f,42,(uint8_t[]){0xe0,9},2));
    f.owned=true;
    assert(!write_bytes(&f,42,(uint8_t[]){0xe1,9},2));assert(!one(&f,55,1));
    f.fail_read=true;f.status[9]=2; /* STOP must not depend on healthy reads. */
    assert(one(&f,40,0)&&f.stops==1&&!f.torque&&!f.owned);
    f.fail_read=false;f.status[9]=0;
    assert(one(&f,33,4));assert(!one(&f,40,1)); /* unsupported source mode is not silently emulated */
}

static unsigned packet(uint8_t *wire,uint8_t node,uint8_t op,const uint8_t *p,unsigned n)
{
    unsigned sum=node+n+2+op;wire[0]=wire[1]=255;wire[2]=node;wire[3]=(uint8_t)(n+2);wire[4]=op;
    for(unsigned i=0;i<n;i++){wire[5+i]=p[i];sum+=p[i];}
    wire[5+n]=(uint8_t)~sum;return n+6;
}
static unsigned transact(struct lean_sts *parser,uint8_t node,uint8_t op,const uint8_t *p,unsigned n)
{
    uint8_t wire[128];unsigned size=packet(wire,node,op,p,n);
    for(unsigned i=0;i<size;i++)assert(lean_sts_feed(parser,wire[i],i*60)==(i==size-1));
    return lean_sts_dispatch(parser);
}
static void parser_and_fixed_baud(void)
{
    struct fixture f;struct lean_sts parser;uint8_t old[88];init(&f);
    static const struct lean_sts_io io={lean_registers_id,lean_registers_status,lean_registers_reply_level,
        lean_registers_read,lean_registers_write,lean_registers_pending,0};
    lean_sts_init(&parser,&io,&f.table,6000);
    assert(transact(&parser,1,3,(uint8_t[]){55,0},2)==6);
    assert(transact(&parser,1,3,(uint8_t[]){5,9},2)==6);
    assert(parser.tx[2]==1&&f.table.regs[5]==9&&f.payload[5]==9);
    unsigned saves=f.saves,applies=f.applies;
    for(unsigned baud=1;baud<256;baud++){
        assert(transact(&parser,9,3,(uint8_t[]){6,(uint8_t)baud},2)==6&&parser.tx[4]==0x40);
        assert(!f.table.regs[6]&&f.saves==saves&&f.applies==applies);
    }
    assert(transact(&parser,9,4,(uint8_t[]){6,2},2)==6&&parser.tx[4]==0x40&&!parser.has_staged);
    assert(transact(&parser,9,0x83,(uint8_t[]){6,1,9,2},4)==6&&parser.tx[4]==0x40&&!f.table.regs[6]);
    assert(transact(&parser,9,3,(uint8_t[]){6,0},2)==6&&!parser.tx[4]&&f.saves==saves);
    assert(one(&f,40,0));lean_sts_after_tx(&parser);
    memcpy(old,f.table.regs,88);
    assert(transact(&parser,9,4,(uint8_t[]){42,0xdf,9},3)==6);
    assert(f.table.regs[64]==1&&f.table.regs[42]==old[42]);
    f.owned=true;
    assert(transact(&parser,9,5,old,0)==6&&parser.tx[4]==0x40);
    assert(!f.table.regs[64]&&f.table.regs[42]==old[42]);
    f.owned=false;
    assert(transact(&parser,9,4,(uint8_t[]){42,0xdf,9},3)==6);
    assert(transact(&parser,9,5,old,0)==6&&!parser.tx[4]);
    assert(f.table.regs[42]==0xdf&&f.table.regs[43]==9);
    /* A failed coherent native read uses an error packet, no invented zeros. */
    f.fail_read=true;assert(transact(&parser,9,2,(uint8_t[]){56,2},2)==6&&parser.tx[4]==0x40);
}

int main(void)
{
    codec_and_permissions();validation_and_controls();parser_and_fixed_baud();
    puts("PASS native49 settings grouping, permissions/lock, atomic validation, ownership STOP, source callback, native parser ID/fixed-1M/ACTION/readback");
    return 0;
}
