#include "source_banks.h"
#include <string.h>

/* No packed structs or unaligned loads: this is also valid on Cortex-M3. */
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (uint16_t)p[1]<<8); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)get16(p) | (uint32_t)get16(p+2)<<16; }
static void put16(uint8_t *p, uint16_t x) { p[0]=(uint8_t)x; p[1]=(uint8_t)(x>>8); }
static void put32(uint8_t *p, uint32_t x) { put16(p,(uint16_t)x); put16(p+2,(uint16_t)(x>>16)); }
static int expired(uint32_t now, uint32_t deadline) { return now-deadline < UINT32_C(0x80000000); }
static int fresh(uint32_t now, uint32_t tick, uint32_t limit) { return now-tick <= limit; }
static uint32_t magnitude(int32_t value) { return value<0 ? 0u-(uint32_t)value : (uint32_t)value; }

static void stop_with(struct sb_state *s, uint32_t fault, int idle_now)
{
    s->faults |= fault;
    if (!s->stopped) {
        s->stopped=1;
        s->leased=0;
        s->pending_idle=1;
        /* Release first, before any source-side operation can take time. */
        s->ops.release(s->ctx,s->faults);
    }
    if (idle_now && s->pending_idle) {
        s->pending_idle=0;
        s->ops.idle(s->ctx);
    }
}

static uint32_t inspect(const struct sb_state *s, const struct sb_snapshot *p, uint32_t now)
{
    uint32_t faults=0;
    if (p->generation!=s->config.generation) faults|=SB_F_PROFILE;
    if ((p->flags&3)!=3 || (p->flags&~7u) || p->motor_phase>=16384 || p->output_raw>=4096 ||
        ((uint32_t)p->motor_unwrapped&16383u)!=p->motor_phase ||
        ((uint32_t)p->output_unwrapped&4095u)!=p->output_raw ||
        !fresh(now,p->motor_tick,s->limits.sensor_age_ticks) ||
        !fresh(now,p->output_tick,s->limits.sensor_age_ticks)) faults|=SB_F_SENSOR;
    if (!p->current_valid || !fresh(now,p->current_tick,s->limits.current_age_ticks) ||
        magnitude(p->current_native)>s->limits.current_max_native) faults|=SB_F_CURRENT;
    if (p->motor_unwrapped<s->limits.motor_min || p->motor_unwrapped>s->limits.motor_max ||
        p->output_unwrapped<s->limits.output_min || p->output_unwrapped>s->limits.output_max) faults|=SB_F_POSITION;
    if (magnitude(p->physical_pwm)>s->limits.pwm_max) faults|=SB_F_PWM;
    if (p->alarms) faults|=SB_F_ALARM;
    if (p->board_inhibit) faults|=SB_F_RELEASE;
    if (now-s->last_tick>=UINT32_C(0x80000000) || now-p->cycle_tick>=UINT32_C(0x80000000) ||
        now-p->pwm_tick>=UINT32_C(0x80000000) ||
        ((p->flags&4) && (now-p->loop_tick>=UINT32_C(0x80000000) ||
                          p->loop_tick-p->applied_tick>=UINT32_C(0x80000000)))) faults|=SB_F_CLOCK;
    return faults;
}

static void physical(struct sb_state *s, struct sb_snapshot *p)
{
    uint32_t key=s->ops.lock_snapshot(s->ctx);
    s->ops.physical_snapshot(s->ctx,p);
    s->ops.unlock_snapshot(s->ctx,key);
}

int sb_init(struct sb_state *s, const struct sb_config *c, const struct sb_limits *l,
            const struct sb_ops *ops, void *ctx)
{
    struct sb_snapshot p;
    uint32_t now;
    memset(s,0,sizeof(*s));
    if (!c || !l || !ops || !c->clock_hz || !c->loop_ticks ||
        c->loop_ticks>c->max_lease_ticks || c->max_lease_ticks>=UINT32_C(0x80000000) ||
        l->motor_min>=l->motor_max || l->output_min>=l->output_max ||
        !l->current_max_native || !l->pwm_max || l->pwm_max>1000 ||
        !l->sensor_age_ticks || l->sensor_age_ticks>=UINT32_C(0x80000000) ||
        !l->current_age_ticks || l->current_age_ticks>=UINT32_C(0x80000000) ||
        !ops->ticks || !ops->lock_snapshot || !ops->unlock_snapshot || !ops->physical_snapshot ||
        !ops->capture_bank || !ops->receive_bank || !ops->idle || !ops->release) return 0;
    s->config=*c; s->limits=*l; s->ops=*ops; s->ctx=ctx;
    physical(s,&p);
    now=s->ops.ticks(ctx); s->last_tick=now;
    s->motor_errors=p.motor_errors; s->output_errors=p.output_errors;
    s->faults=inspect(s,&p,now);
    if (!p.released || p.physical_pwm) s->faults|=SB_F_RELEASE;
    if (s->faults) return 0;
    s->ready=1;
    return 1;
}

int sb_check(struct sb_state *s)
{
    struct sb_snapshot p;
    uint32_t now,faults;
    if (!s->ready) return 0;
    if (s->stopped) { stop_with(s,0,1); return 0; }
    physical(s,&p);
    now=s->ops.ticks(s->ctx);
    faults=inspect(s,&p,now);
    s->motor_errors=p.motor_errors; s->output_errors=p.output_errors;
    if (s->leased && expired(now,s->deadline)) faults|=SB_F_LEASE;
    s->last_tick=now;
    if (faults) { stop_with(s,faults,1); return 0; }
    return 1;
}

uint16_t sb_output_cap_now(struct sb_state *s)
{
    struct sb_snapshot p;
    uint32_t now,faults;
    if (!s->ready || s->stopped || !s->leased) return 0;
    physical(s,&p);
    now=s->ops.ticks(s->ctx);
    faults=inspect(s,&p,now);
    s->motor_errors=p.motor_errors; s->output_errors=p.output_errors;
    if (expired(now,s->deadline)) faults|=SB_F_LEASE;
    s->last_tick=now;
    if (faults) {
        stop_with(s,faults,0);
        return 0;
    }
    return s->limits.pwm_max;
}

void sb_stop(struct sb_state *s) { if (s->ready) stop_with(s,SB_F_RELEASE,1); }

static enum sb_result reject(struct sb_state *s, enum sb_result result, uint32_t sequence)
{
    s->reply_error=(uint8_t)result; s->error_sequence=sequence;
    return result;
}

static void freeze(struct sb_state *s, const struct sb_snapshot *p, uint32_t sequence,
                   uint32_t received, const uint16_t ints[16], const uint8_t chars[16])
{
    uint8_t *r=s->frozen;
    const uint32_t words[10]={sequence,s->config.generation,p->loop_number,p->loop_tick,
        p->cycle_tick,received,p->motor_tick,p->output_tick,p->applied_sequence,p->pwm_tick};
    unsigned i;
    memcpy(r,"SR\1\0",4);
    for (i=0;i<10;i++) put32(r+4+i*4,words[i]);
    for (i=0;i<16;i++) put16(r+44+i*2,ints[i]);
    memcpy(r+76,chars,16);
    put32(r+92,(uint32_t)p->motor_unwrapped);
    put16(r+96,(uint16_t)p->physical_pwm);
    put16(r+98,p->motor_phase); put16(r+100,p->output_raw);
    put16(r+102,s->seen ? p->flags : 0); /* initialized source bank is not a fresh measurement */
    put32(r+104,p->motor_count); put32(r+108,p->output_count);
    put32(r+112,p->applied_tick); put32(r+116,p->pwm_sequence);
    s->capture_motor_errors=p->motor_errors; s->capture_output_errors=p->output_errors;
}

enum sb_result sb_write(struct sb_state *s, unsigned address, const uint8_t *data,
                        size_t size, uint32_t received, int direct_unicast)
{
    struct sb_snapshot p;
    uint16_t ints[16];
    uint8_t chars[16];
    uint32_t sequence=0,lease,now,key,faults,next;
    unsigned i;
    if (size>=20 && data) sequence=get32(data+16);
    if (!s->ready) return reject(s,SB_INACTIVE,sequence);
    if (address!=SB_AE || !direct_unicast || size!=SB_REQUEST_SIZE || !data ||
        memcmp(data,"BC\1\0",4)) return reject(s,SB_PACKET,sequence);
    if (memcmp(data+4,s->config.uid,12) || get32(data+20)!=s->config.generation)
        return reject(s,SB_IDENTITY,sequence);
    /* Original empty source packets do not call receiveComplete. Do not turn
     * one into a control change, sticky-flag consumption or a lease renewal. */
    if (!(get32(data+28)|get32(data+32))) return reject(s,SB_PACKET,sequence);
    if (!sequence) return reject(s,SB_SEQUENCE,sequence);
    if (s->seen && sequence==s->sequence) {
        if (memcmp(data,s->request,SB_REQUEST_SIZE)) return reject(s,SB_SEQUENCE,sequence);
        s->reply_error=s->transaction_result;
        s->error_sequence=sequence;
        return (enum sb_result)s->transaction_result; /* archival: NEVER re-arm */
    }
    next=s->sequence+1u; if (!next) next=1;
    if (s->seen && sequence!=next) return reject(s,SB_SEQUENCE,sequence);
    if (s->stopped) return reject(s,SB_INACTIVE,sequence);
    lease=get32(data+24);
    if (lease<s->config.loop_ticks || lease>s->config.max_lease_ticks)
        return reject(s,SB_LEASE,sequence);
    now=s->ops.ticks(s->ctx);
    if (now-received>=lease) return reject(s,SB_LEASE,sequence);
    if (!sb_check(s)) return reject(s,SB_SAFETY,sequence);
    key=s->ops.lock_snapshot(s->ctx);
    s->ops.physical_snapshot(s->ctx,&p);
    now=s->ops.ticks(s->ctx);
    faults=inspect(s,&p,now);
    if (now-received>=lease) faults|=SB_F_LEASE;
    if (faults) {
        s->ops.unlock_snapshot(s->ctx,key);
        stop_with(s,faults,1);
        return reject(s,SB_SAFETY,sequence);
    }
    s->ops.capture_bank(s->ctx,ints,chars,s->seen);
    s->ops.physical_snapshot(s->ctx,&p);
    now=s->ops.ticks(s->ctx);
    faults=inspect(s,&p,now);
    /* Receipt clocks are in the device clock domain, not host/dispatch time. */
    if (s->seen && (p.flags&4) && chars[11]!=(uint8_t)p.loop_number) faults|=SB_F_CLOCK;
    if (p.cycle_tick-received>=UINT32_C(0x80000000)) faults|=SB_F_CLOCK;
    if (now-received>=lease) faults|=SB_F_LEASE;
    if (!faults) freeze(s,&p,sequence,received,ints,chars);
    s->ops.unlock_snapshot(s->ctx,key);
    if (faults) { stop_with(s,faults,1); return reject(s,SB_SAFETY,sequence); }
    memcpy(s->request,data,SB_REQUEST_SIZE);
    s->sequence=sequence; s->seen=1; s->reply_error=0; s->transaction_result=SB_OK;
    s->deadline=received+lease; s->leased=1; s->last_tick=now;
    for (i=0;i<16;i++) ints[i]=get16(data+36+i*2);
    memcpy(chars,data+68,16);
    /* Immutable reply was copied before writes. Core gain calculations occur
     * after unlocking; core steps cannot interleave in this foreground owner. */
    s->ops.receive_bank(s->ctx,ints,chars,get16(data+32),get16(data+34));
    if (!sb_check(s)) {
        s->transaction_result=SB_SAFETY;
        return reject(s,SB_SAFETY,sequence);
    }
    return SB_OK;
}

int sb_read(const struct sb_state *s, unsigned address, uint8_t *out, size_t size)
{
    if (!out || !s->ready) return 0;
    if (address==SB_AD && size==SB_DESCRIPTOR_SIZE) {
        memcpy(out,"SB\1\0",4); memcpy(out+4,s->config.uid,12);
        put32(out+16,s->config.generation); put32(out+20,s->config.clock_hz);
        put32(out+24,s->config.loop_ticks); put32(out+28,s->config.max_lease_ticks);
        put16(out+32,SB_REQUEST_SIZE); put16(out+34,SB_REPLY_SIZE);
        put32(out+36,SB_CAP_ATOMIC_BANK|SB_CAP_DEVICE_CLOCKS|SB_CAP_STS_ONLY);
        return 1;
    }
    if (address!=SB_AF || size!=SB_REPLY_SIZE) return 0;
    if (s->reply_error || !s->seen) {
        memset(out,0,SB_REPLY_SIZE); memcpy(out,"SR\1",3);
        out[3]=s->reply_error ? s->reply_error : SB_NO_RECEIPT;
        put32(out+4,s->error_sequence); put32(out+8,s->config.generation);
    } else memcpy(out,s->frozen,SB_REPLY_SIZE);
    return 1;
}
