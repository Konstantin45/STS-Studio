#include "../reference/source_banks.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>

_Static_assert(sizeof(struct sb_snapshot)==92,"snapshot stack size");
_Static_assert(offsetof(struct sb_snapshot,temperature_observation)==88,"temperature appended after original wire snapshot");
_Static_assert(offsetof(struct sb_snapshot,physical_pwm)==80,"PWM offset");
_Static_assert(offsetof(struct sb_snapshot,board_faults)==84,"fault mask fills former padding");

struct board {
    struct sb_state state;
    struct sb_snapshot physical;
    uint16_t ints[16];
    uint8_t chars[16];
    uint32_t now, receive_delay;
    unsigned lock, snapshots, captures, cycles, receives, releases, idles, in_core;
    uint16_t write_int, write_char;
    uint8_t mismatch_loop, capture_fault;
};
static void p16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8); }
static void p32(uint8_t *p,uint32_t v) { p16(p,(uint16_t)v);p16(p+2,(uint16_t)(v>>16)); }
static uint32_t ticks(void *ctx) { return ((struct board *)ctx)->now; }
static uint32_t lock(void *ctx) { struct board *b=ctx; assert(!b->lock);b->lock=1;return 17; }
static void unlock(void *ctx,uint32_t key) { struct board *b=ctx; assert(b->lock && key==17);b->lock=0; }
static void snapshot(void *ctx,struct sb_snapshot *p)
{
    struct board *b=ctx;uint32_t key=lock(ctx);b->snapshots++;
    *p=b->physical;p->cycle_tick=b->now;
    unlock(ctx,key);
}
static void capture(void *ctx,uint16_t ints[16],uint8_t chars[16],bool cycle)
{
    struct board *b=ctx;assert(!b->lock);b->captures++;
    if (cycle) {
        b->cycles++;b->ints[5]++;
        b->chars[11]=(uint8_t)(b->physical.loop_number+b->mismatch_loop);
    }
    memcpy(ints,b->ints,sizeof(b->ints));memcpy(chars,b->chars,sizeof(b->chars));
    /* IRQ-owned safety changes can occur during unlocked bank calculations. */
    if(b->capture_fault==1)b->physical.board_faults=SB_F_RELEASE;
    if(b->capture_fault==2)b->physical.current_native=501;
    if(b->capture_fault==3)b->physical.alarms=2;
}
static void receive(void *ctx,const uint16_t ints[16],const uint8_t chars[16],uint16_t wi,uint16_t wc)
{
    struct board *b=ctx;unsigned i;assert(!b->lock && !b->in_core);
    /* Frozen bank must already contain the PRE-write words, even if this
     * command writes a telemetry bank or costs time computing new gains. */
    assert(b->state.frozen[44]==(uint8_t)b->ints[0]);
    assert(b->state.frozen[45]==(uint8_t)(b->ints[0]>>8));
    b->write_int=wi;b->write_char=wc;b->receives++;
    for (i=0;i<16;i++) {
        if (wi&(1u<<i)) b->ints[i]=ints[i];
        if (wc&(1u<<i)) b->chars[i]=chars[i];
    }
    b->now+=b->receive_delay;
}
static void idle(void *ctx) { struct board *b=ctx;assert(!b->lock && !b->in_core);b->idles++; }
static void release(void *ctx,uint32_t faults)
{
    struct board *b=ctx;assert(!b->lock && faults);b->releases++;
    b->physical.physical_pwm=0;b->physical.released=1;
}
static const struct sb_ops ops={ticks,snapshot,capture,receive,idle,release};
static struct sb_limits limits={-10000,10000,-4096,8192,500,60000,60000,120};
static struct sb_config config={{0,1,2,3,4,5,6,7,8,9,10,11},19,6000000,3600,360000};

static void update_time(struct board *b,uint32_t now)
{
    b->now=now;b->physical.motor_tick=now-200;b->physical.output_tick=now-300;
    b->physical.current_tick=now-400;b->physical.pwm_tick=now-500;
    b->physical.loop_tick=now-600;b->physical.applied_tick=now-700;
}
static void prepare(struct board *b)
{
    unsigned i;memset(b,0,sizeof(*b));
    b->physical=(struct sb_snapshot){.generation=19,.motor_unwrapped=-1,.motor_phase=16383,
        .output_unwrapped=2050,.output_raw=2050,.flags=7,.current_valid=1,
        .current_native=12,.released=1,.motor_errors=7,.output_errors=9,
        .loop_number=100,.motor_count=300,.output_count=200,.pwm_sequence=70};
    update_time(b,100000);
    for(i=0;i<16;i++) { b->ints[i]=(uint16_t)(100+i);b->chars[i]=(uint8_t)(128+i); }
    b->ints[0]=65535;
    assert(sb_init(&b->state,&config,&limits,&ops,b));
}
static void request(uint8_t q[84],uint32_t sequence)
{
    memset(q,0,84);memcpy(q,"BC\1\0",4);memcpy(q+4,config.uid,12);
    p32(q+16,sequence);p32(q+20,19);p32(q+24,180000);
    p16(q+28,0xffff);p16(q+30,0xffff);
}
static void first(struct board *b,uint8_t q[84])
{
    request(q,7);p16(q+34,1u<<3);q[68+3]=14;
    assert(sb_write(&b->state,SB_AE,q,84,b->now-1,1)==SB_OK);
    assert(b->captures==1 && b->cycles==0 && b->receives==1);
}
static void hex(const char *name,const uint8_t *p,unsigned size)
{
    unsigned i;printf("%s ",name);for(i=0;i<size;i++)printf("%02x",p[i]);putchar('\n');
}

static void transaction_and_wire(void)
{
    struct board b;uint8_t q[84],out[120],frozen[120],changed[84];
    uint32_t deadline;unsigned calls;
    prepare(&b);
    assert(sb_read(&b.state,SB_AD,out,40));hex("descriptor",out,40);
    assert(sb_read(&b.state,SB_AF,out,120) && out[3]==SB_NO_RECEIPT);
    assert(!sb_read(&b.state,SB_AD,out,39));assert(!sb_read(&b.state,SB_AF,out,119));
    first(&b,q);
    assert(sb_read(&b.state,SB_AF,out,120));hex("first",out,120);
    assert(out[102]==0 && out[103]==0);assert(b.chars[3]==14);
    update_time(&b,b.now+6000);
    b.physical.physical_pwm=-120;b.physical.released=0;
    b.physical.applied_sequence=7;b.physical.motor_unwrapped=-2;b.physical.motor_phase=16382;
    request(q,8);p16(q+32,5);p16(q+34,2);p16(q+36,0x8000);p16(q+40,0xffff);q[69]=1;
    assert(sb_write(&b.state,SB_AE,q,84,b.now-1,1)==SB_OK);
    assert(b.captures==2 && b.cycles==1 && b.receives==2);
    assert(b.write_int==5 && b.write_char==2);
    assert(b.ints[0]==0x8000 && b.ints[2]==0xffff && b.ints[1]==101 && b.chars[1]==1);
    assert(sb_read(&b.state,SB_AF,out,120));hex("second",out,120);memcpy(frozen,out,120);
    assert(out[44]==255 && out[45]==255 && out[102]==7);
    deadline=b.state.deadline;calls=b.snapshots;
    update_time(&b,b.now+6000);b.ints[0]=123;
    /* Recover a lost ACK by reading the frozen reply without replaying WRITE. */
    assert(sb_read(&b.state,SB_AF,out,120) && !memcmp(out,frozen,120));
    assert(sb_read(&b.state,SB_AF,out,120) && b.snapshots==calls);
    assert(sb_write(&b.state,SB_AE,q,84,b.now,1)==SB_SEQUENCE);
    assert(b.state.deadline==deadline && b.snapshots==calls && b.captures==2 && b.receives==2);
    memcpy(changed,q,84);changed[36]^=1;
    assert(sb_write(&b.state,SB_AE,changed,84,b.now,1)==SB_SEQUENCE);
    assert(sb_read(&b.state,SB_AF,out,120) && out[3]==SB_SEQUENCE);hex("collision",out,120);
    assert(!memcmp(b.state.frozen,frozen,120));
    assert(sb_write(&b.state,SB_AE,q,84,b.now,1)==SB_SEQUENCE);
    assert(!memcmp(b.state.frozen,frozen,120));
    request(q,9);p16(q+28,0);p16(q+30,0);
    assert(sb_write(&b.state,SB_AE,q,84,b.now-1,1)==SB_PACKET);
    assert(b.captures==2 && b.receives==2 && b.state.deadline==deadline);
    p16(q+32,2); /* valid write-only source packet, no requested reads */
    assert(sb_write(&b.state,SB_AE,q,84,b.now-1,1)==SB_OK);
    assert(b.cycles==2); /* onComCycle even when no register was requested */
}

static void validation(void)
{
    struct board b;uint8_t q[84];unsigned variant;
    for(variant=0;variant<10;variant++) {
        enum sb_result expected=SB_PACKET;
        size_t size=84;int unicast=1;uint32_t received;
        prepare(&b);request(q,7);received=b.now-1;
        switch(variant) {
        case 0:q[0]='X';break;
        case 1:q[4]^=1;expected=SB_IDENTITY;break;
        case 2:p32(q+20,20);expected=SB_IDENTITY;break;
        case 3:p32(q+16,0);expected=SB_SEQUENCE;break;
        case 4:p32(q+24,3599);expected=SB_LEASE;break;
        case 5:p32(q+24,360001);expected=SB_LEASE;break;
        case 6:size=83;break;
        case 7:unicast=0;break;
        case 8:received=b.now-180000;expected=SB_LEASE;break;
        case 9:received=b.now+1;expected=SB_LEASE;break;
        }
        assert(sb_write(&b.state,SB_AE,q,size,received,unicast)==expected);
        assert(!b.captures && !b.receives && !b.releases && !b.state.leased);
    }
    prepare(&b);first(&b,q);request(q,9);
    assert(sb_write(&b.state,SB_AE,q,84,b.now-1,1)==SB_SEQUENCE);
    assert(b.captures==1 && b.receives==1);
    /* Payload pointers may be unaligned: no architecture-dependent casts. */
    { uint8_t misaligned[85];request(misaligned+1,8);
      assert(sb_write(&b.state,SB_AE,misaligned+1,84,b.now-1,1)==SB_OK); }
}

static void expiry_and_wrap(void)
{
    struct board b;uint8_t q[84],frozen[120],out[120];uint32_t deadline;
    prepare(&b);update_time(&b,UINT32_MAX-5000);
    /* Fresh board/core reset at the new clock epoch, no silent clock reset. */
    assert(sb_init(&b.state,&config,&limits,&ops,&b));
    request(q,UINT32_MAX);
    assert(sb_write(&b.state,SB_AE,q,84,b.now-1,1)==SB_OK);
    update_time(&b,b.now+10000);request(q,1);
    assert(sb_write(&b.state,SB_AE,q,84,b.now-1,1)==SB_OK);
    assert(sb_read(&b.state,SB_AF,frozen,120));deadline=b.state.deadline;
    update_time(&b,deadline-1);assert(sb_check(&b.state));assert(sb_output_cap_now(&b.state)==120);
    b.now=deadline;b.in_core=1;
    assert(!sb_output_cap_now(&b.state));assert(b.releases==1 && !b.idles);
    b.in_core=0;assert(!sb_check(&b.state));assert(b.idles==1);
    assert(sb_read(&b.state,SB_AF,out,120) && out[3]==SB_INACTIVE);
    assert(!memcmp(out+108,"FD2\0",4));memcpy(frozen,b.state.frozen,120);
    assert(sb_write(&b.state,SB_AE,q,84,b.now,1)==SB_SEQUENCE);
    assert(b.state.deadline==deadline && !sb_output_cap_now(&b.state));
    assert(!memcmp(b.state.frozen,frozen,120));
    request(q,2);assert(sb_write(&b.state,SB_AE,q,84,b.now,1)==SB_INACTIVE);
    assert(b.receives==2 && b.captures==2);
    prepare(&b);request(q,7);b.receive_delay=180000;
    assert(sb_write(&b.state,SB_AE,q,84,b.now-1,1)==SB_SAFETY);
    assert(b.state.faults&SB_F_LEASE);assert(b.releases==1 && b.idles==1);
    assert(sb_read(&b.state,SB_AF,out,120) && out[3]==SB_SAFETY);
    assert(sb_write(&b.state,SB_AE,q,84,b.now,1)==SB_SEQUENCE);
    assert(sb_read(&b.state,SB_AF,out,120) && out[3]==SB_SEQUENCE);
    assert(b.receives==1 && b.captures==1 && b.releases==1);
}

static void envelope(void)
{
    struct board b;uint8_t q[84];unsigned variant;
    for(variant=0;variant<12;variant++) {
        uint32_t expected=0;prepare(&b);first(&b,q);
        switch(variant) {
        case 0:b.physical.current_native=501;expected=SB_F_CURRENT;break;
        case 1:b.physical.current_native=INT32_MIN;expected=SB_F_CURRENT;break;
        case 2:b.physical.current_valid=0;expected=SB_F_CURRENT;break;
        case 3:b.physical.current_tick=b.now-60001;expected=SB_F_CURRENT;break;
        case 4:b.physical.motor_unwrapped=10001;b.physical.motor_phase=10001;expected=SB_F_POSITION;break;
        case 5:b.physical.output_unwrapped=-4097;b.physical.output_raw=4095;expected=SB_F_POSITION;break;
        case 6:b.physical.physical_pwm=-121;expected=SB_F_PWM;break;
        case 7:b.physical.alarms=2;expected=SB_F_ALARM;break;
        case 8:b.physical.flags&=(uint16_t)~1u;expected=SB_F_SENSOR;break;
        case 9:b.physical.output_tick=b.now-60001;expected=SB_F_SENSOR;break;
        case 10:b.physical.generation++;expected=SB_F_PROFILE;break;
        case 11:b.physical.loop_tick=b.now+1;expected=SB_F_CLOCK;break;
        }
        assert(!sb_check(&b.state));assert(b.state.faults&expected);
        assert(b.releases==1 && b.idles==1 && !sb_output_cap_now(&b.state));
        assert(!sb_check(&b.state) && b.releases==1 && b.idles==1);
        request(q,8);assert(sb_write(&b.state,SB_AE,q,84,b.now,1)==SB_INACTIVE);
    }
    prepare(&b);b.physical.released=0;
    assert(!sb_init(&b.state,&config,&limits,&ops,&b));assert(b.state.faults&SB_F_RELEASE);
    assert(!b.captures && !b.receives && !b.releases);
    prepare(&b);{ struct sb_limits bad=limits;bad.pwm_max=1001;
      assert(!sb_init(&b.state,&config,&bad,&ops,&b)); }
    prepare(&b);first(&b,q);sb_stop(&b.state);assert(b.idles==1 && b.releases==1);
    prepare(&b);first(&b,q);b.mismatch_loop=1;request(q,8);
    assert(sb_write(&b.state,SB_AE,q,84,b.now-1,1)==SB_SAFETY);
    assert(b.state.faults&SB_F_CLOCK);assert(b.receives==1 && b.releases==1);
    /* A recovered I2C attempt is diagnostic history. Fresh, valid new samples
     * within the original age/envelope limits remain safe to consume. */
    prepare(&b);first(&b,q);b.physical.motor_errors++;b.physical.output_errors++;
    assert(sb_check(&b.state) && sb_output_cap_now(&b.state)==120);
    assert(b.state.motor_errors==8 && b.state.output_errors==10 && !b.releases);
    request(q,8);assert(sb_write(&b.state,SB_AE,q,84,b.now-1,1)==SB_OK);
    assert(b.state.capture_motor_errors==8 && b.state.capture_output_errors==10);
    assert(b.receives==2 && !b.releases);
    /* Alarm/user STOP arriving DURING a source step cannot be undone by the
     * next physical write. No reentrant source idle occurs inside that step. */
    for(variant=0;variant<2;variant++) {
        prepare(&b);first(&b,q);b.in_core=1;
        if (variant) b.physical.board_faults=SB_F_RELEASE;else b.physical.alarms=2;
        assert(!sb_output_cap_now(&b.state));assert(b.releases==1 && !b.idles);
        b.in_core=0;assert(!sb_check(&b.state));assert(b.idles==1);
    }
    for(variant=1;variant<=3;variant++) {
        uint8_t before[SB_REPLY_SIZE];
        prepare(&b);first(&b,q);memcpy(before,b.state.frozen,sizeof before);
        request(q,8);b.capture_fault=(uint8_t)variant;
        assert(sb_write(&b.state,SB_AE,q,84,b.now-1,1)==SB_SAFETY);
        assert(b.receives==1 && b.releases==1 && b.idles==1);
        assert(memcmp(before,b.state.frozen,sizeof before));
        assert(!memcmp(b.state.frozen+108,"FD2\0",4));
    }
}

static void retained_event_clocks(void)
{
    const uint32_t times[]={0x7fffffffu,0x80000000u,0x80001000u,0xfffffff0u,0x20u};
    for(unsigned i=0;i<sizeof times/sizeof times[0];i++)for(unsigned nonzero=0;nonzero<2;nonzero++){
        struct board b;uint8_t q[84],out[120];prepare(&b);update_time(&b,times[i]);
        b.physical.pwm_tick=nonzero ? 42:0;b.physical.applied_tick=nonzero ? 73:0;
        b.physical.pwm_sequence=b.physical.applied_sequence=nonzero ? 9:0;
        assert(sb_init(&b.state,&config,&limits,&ops,&b));
        request(q,1);assert(sb_write(&b.state,SB_AE,q,84,b.now-1,1)==SB_OK);
        assert(sb_read(&b.state,SB_AF,out,120));
        assert(!memcmp(out+40,&b.physical.pwm_tick,4));
        assert(!memcmp(out+112,&b.physical.applied_tick,4));
        assert(sb_check(&b.state) && !b.state.faults);
    }
}

static void error_fault_receipt(void)
{
    struct board b;uint8_t q[84],out[120],again[120];
    const uint32_t board_causes[]={SB_F_CLOCK,SB_F_CURRENT,SB_F_SENSOR,SB_F_RELEASE,
                                  SB_F_CLOCK|SB_F_CURRENT};
    for(unsigned i=0;i<sizeof(board_causes)/sizeof(board_causes[0]);i++){
        prepare(&b);first(&b,q);b.physical.board_faults=board_causes[i];
        assert(!sb_check(&b.state) && b.state.faults==board_causes[i]);
        request(q,8);assert(sb_write(&b.state,SB_AE,q,84,b.now,1)==SB_INACTIVE);
        assert(sb_read(&b.state,SB_AF,out,120));
        assert(!memcmp(out+12,&board_causes[i],4));
        assert(b.releases==1 && b.idles==1);
    }
    prepare(&b);assert(sb_read(&b.state,SB_AF,out,120));
    assert(out[3]==SB_NO_RECEIPT && !memcmp(out+12,"\0\0\0\0",4));
    first(&b,q);assert(sb_read(&b.state,SB_AF,out,120));
    assert(!out[3] && !memcmp(out+12,&b.physical.loop_number,4));
    b.physical.current_native=501;b.physical.alarms=2;
    assert(!sb_check(&b.state));assert(b.state.faults==(SB_F_CURRENT|SB_F_ALARM));
    request(q,8);assert(sb_write(&b.state,SB_AE,q,84,b.now,1)==SB_INACTIVE);
    assert(sb_read(&b.state,SB_AF,out,120));
    assert(out[3]==SB_INACTIVE && !memcmp(out+12,&b.state.faults,4));
    assert(!memcmp(out+108,"FD2\0",4));
    assert(sb_read(&b.state,SB_AF,again,120) && !memcmp(out,again,120));
    /* The later rejection does not erase the original latched reason. */
    request(q,9);q[0]=0;assert(sb_write(&b.state,SB_AE,q,84,b.now,1)==SB_PACKET);
    assert(sb_read(&b.state,SB_AF,out,120));
    assert(out[3]==SB_PACKET && !memcmp(out+12,&b.state.faults,4));
    prepare(&b);first(&b,q);b.now=b.state.deadline;
    assert(!sb_check(&b.state) && (b.state.faults&SB_F_LEASE));
    request(q,8);assert(sb_write(&b.state,SB_AE,q,84,b.now,1)==SB_INACTIVE);
    assert(sb_read(&b.state,SB_AF,out,120) && !memcmp(out+12,&b.state.faults,4));
}

static void first_failure_snapshot(void)
{
    struct board b;uint8_t q[84],out[120],saved[104];struct sb_snapshot expected;
    /* An old executed MT frame and a newly changed I2C error counter are both
     * retained exactly; a later successful acquisition cannot rewrite them. */
    prepare(&b);first(&b,q);b.physical.motor_tick=b.now-60001;
    b.physical.motor_errors=10;b.physical.physical_pwm=-20;b.physical.released=0;
    b.physical.temperature_observation=400u|(4095u<<12)|(40u<<24);
    expected=b.physical;expected.cycle_tick=b.now;
    assert(!sb_check(&b.state));
    assert(sb_read(&b.state,SB_AF,out,120) && out[3]==SB_INACTIVE);
    assert(!memcmp(out+16,&expected,88));
    assert(!memcmp(out+104,&b.now,4) && !memcmp(out+108,"FD2\0",4));
    assert(out[112]==SB_F_SENSOR && !out[113] && !out[114] && !out[115]);
    assert(!memcmp(out+116,&expected.temperature_observation,4));
    hex("failure_snapshot",out,120);
    memcpy(saved,out+16,104);
    update_time(&b,b.now+70000);b.physical.motor_errors=40;b.physical.output_errors=50;b.physical.temperature_observation=0;
    sb_stop(&b.state);assert(!sb_check(&b.state));
    request(q,8);assert(sb_write(&b.state,SB_AE,q,84,b.now,1)==SB_INACTIVE);
    assert(sb_read(&b.state,SB_AF,out,120) && !memcmp(out+16,saved,104));
    assert(b.state.faults==(SB_F_SENSOR|SB_F_RELEASE));
    /* A non-failing explicit STOP has no invented acquisition failure. */
    prepare(&b);first(&b,q);sb_stop(&b.state);assert(sb_read(&b.state,SB_AF,out,120));
    assert(out[3]==SB_INACTIVE);
    for(unsigned i=16;i<120;i++)assert(!out[i]);
}

int main(void)
{
    transaction_and_wire();validation();expiry_and_wrap();envelope();retained_event_clocks();error_fault_receipt();first_failure_snapshot();
    puts("PASS transaction, immutable snapshot, masks, first packet, duplicate, identity, sequence, wrap, lease, envelope");
    return 0;
}
