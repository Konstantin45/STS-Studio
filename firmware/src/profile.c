// SPDX-License-Identifier: Apache-2.0
#include "profile.h"
#include "as5600.h"
#include "kinematics.h"
#include "encoder_bus.h"
#include "cal_motion.h"
#include "dual_feedback.h"
#include "build_identity.h"
#include "critical.h"
#include <string.h>

enum { PAGE_BYTES=1024, BODY=36, VALID=0x5a3c };
enum { OK, BAD_COMMAND, TORQUE_ON, WRONG_UNIT, STALE, BUSY, BAD_CHUNK, BAD_PROFILE, FLASH_ERROR };
enum { BEGIN=1, CHUNK, VERIFY, COMMIT, ABORT, ROLLBACK, PREVIEW };
extern uint8_t servo_regs_arr[];
extern void flash_page_erase(uint32_t address);
extern void flash_write_halfword(uint16_t *address, uint16_t value);
/* The blank rotor map is 256 zeroes. BSS supplies it without a flash copy. */
static uint8_t defaults[PROFILE_BYTES];
static __attribute__((section(".data.profile_init"))) int8_t active=-1, stage=-1;
static __attribute__((section(".bss.profile_state"))) uint16_t received;
static __attribute__((section(".bss.profile_state"))) uint32_t transaction,last_request;
static __attribute__((section(".bss.profile_state"))) uint8_t verified,result,last_op;
static __attribute__((section(".bss.profile_state"))) uint8_t trial,prior_settings[6],previous_valid;
static __attribute__((section(".bss.profile_state"))) uint32_t arm_by;
static struct {
    uint8_t tag[3], result;
    uint32_t token;
    int32_t accepted;
    uint16_t target, speed;
    int32_t start;
} route __attribute__((section(".data.profile_init"))) = {{'R','T',1},1,0,0,0,0,0};
_Static_assert(sizeof route == 20, "position route receipt layout");
static __attribute__((section(".bss.profile_state"))) uint8_t route_kind;
static __attribute__((section(".bss.profile_state"))) int16_t route_turns;

static const uint8_t *page(int slot) { return (const uint8_t *)(0x08006800u+(unsigned)slot*PAGE_BYTES); }
static uint16_t u16(const uint8_t *p) { uint16_t x; memcpy(&x,p,2); return x; }
static uint32_t u32(const uint8_t *p) { uint32_t x; memcpy(&x,p,4); return x; }
static void put32(uint8_t *p, uint32_t x) { memcpy(p,&x,4); }
static uint32_t crc32(const uint8_t *p, unsigned n)
{
    uint32_t crc=~0u;
    while(n--){
        crc^=*p++;
        for(unsigned i=0;i<8;i++) crc=(crc>>1)^(0xedb88320u & -(crc&1));
    }
    return ~crc;
}
static void read_uid(uint8_t *out)
{
    volatile const uint32_t *id=(volatile const uint32_t *)0x1ffff7ac;
    for(unsigned i=0;i<3;i++) put32(out+4*i,id[i]);
}
static int same_unit(const uint8_t *expected) { uint8_t uid[12]; read_uid(uid); return !memcmp(uid,expected,12); }
void profile_as_command(const uint8_t *p,unsigned len)
{
    if (len==13 && same_unit(p+1)) as_command(p[0]);
}
int route_command(const uint8_t *p, unsigned len)
{
    uint32_t token = len >= 5 ? u32(p+1) : 0;
    uint16_t target = len >= 21 ? u16(p+17) : 0, speed = len >= 21 ? u16(p+19) : 0;
    int16_t turns = len == 23 ? (int16_t)u16(p+21) : 0;
    unsigned result = 1;
    if (token && ((len == 21 && p[0] < 2) || (len == 23 && p[0] == 2))) {
        if (!same_unit(p+5)) result = 2;
        else if (token == route.token) {
            if (p[0] == route_kind && turns == route_turns && target == route.target && speed == route.speed)
                return route.result ? -1 : (int)len;
        } else if (motion_exclusive() || profile_preview() || !encoder_output_fresh() || dual_faulted()) result = 3;
        else result = route_position(target,speed,p[0],turns,&route.accepted,&route.start);
    }
    route.result = result;
    route.token = token;
    route_kind = len ? p[0] : 0;
    route_turns = turns;
    route.target = target;
    route.speed = speed;
    return result ? -1 : (int)len;
}
static unsigned page_size(const uint8_t *p)
{
    static const uint8_t half_sizes[]={PROFILE_BYTES/2,PRECISION_BYTES/2,MODEL_BYTES/2,OBSERVER_BYTES/2};
    unsigned index=p[7]-'1';
    return 2u*half_sizes[index<4 ? index : 0];
}
static int observer_ok(const struct observer_parameters *o,unsigned flags)
{
    if(o->reserved0 || o->reserved[0] || o->reserved[1] ||
           ((flags&BACKLASH) && !(flags&OBSERVER)) ||
           ((flags&(OBSERVER|MODEL_FF)) && (!(flags&MOTOR_POSITION) || !o->damping16 || o->damping16>8192 ||
            !o->gain16 || !o->max_speed || o->max_speed>4095 || !o->low_pwm ||
            o->low_pwm>=o->high_pwm || o->high_pwm>250)) ||
           ((flags&OBSERVER) && (!o->k_position32768 || o->k_position32768>32767 ||
            !o->k_velocity256 || !o->k_disturbance2 ||
            (uint32_t)o->k_position32768*o->k_velocity256<=6292u*o->k_disturbance2)) ||
           ((flags&MODEL_FF) && ((flags&DIRECTIONAL_FF) || !o->ff_limit || o->ff_limit>60)) ||
           ((flags&BACKLASH) && (!o->slack256 || o->slack256>2048 || !o->threshold ||
            o->threshold>60 || o->threshold>o->high_pwm || !o->takeup_speed || o->takeup_speed>32)))return 0;
    return 1;
}
static int coefficients_ok(const uint8_t *p,unsigned size)
{
    static const uint8_t maximum[]={1,64,64,120,100,100};
    static const uint8_t option_maximum[]={8,8,128,128,60,1,0,0};
    if(!p[2] || !p[3] || !p[5])return 0;
    for(unsigned i=sizeof maximum;i--;)
        if(p[i+1]>maximum[i])return 0;
    if(size==PROFILE_BYTES)return p[0]==1 && !p[7];
    const uint8_t *q=p+PROFILE_BYTES;
    for(unsigned i=sizeof option_maximum;i--;)
        if(q[i]>option_maximum[i])return 0;
    if ((p[7]&MOTOR_POSITION) && !(q[0] && q[1])) return 0;
    if (size==PRECISION_BYTES) return p[0]==2 && p[7]<=3;
    if (size==OBSERVER_BYTES) {
        if(p[0]!=4 || ((p[7]&PLANNER_VELOCITY) && (!p[1] || !(p[7]&MOTOR_POSITION))) ||
           !observer_ok((const void *)(p+MODEL_BYTES),p[7]))return 0;
    } else if(p[0]!=3 || p[7]>15)return 0;
    if (p[423] || ((p[7] & (DIRECTIONAL_FF|DRIVE_MODEL)) ==
                                            (DIRECTIONAL_FF|DRIVE_MODEL))) return 0;
    if (p[7]&OUTPUT_MAP) {
        const int8_t *knots=(const int8_t *)p+PRECISION_BYTES;
        for (unsigned i=0;i<128;i++)
            if (knots[(i+1)&127]-knots[i]>=128) return 0;
    }
    if (!(p[7]&DRIVE_MODEL)) return 1;
    int span=p[417]-p[422];
    unsigned speed=u16(p+420);
    if (span<=0 || p[417]>250 || !speed || speed>4095 || (unsigned)u16(p+418)*speed>(1u<<18) ||
        p[400] || p[416]) return 0;
    const int8_t *residual=(const int8_t *)p+400;
    for (unsigned i=1;i<=16;i++)
        if (span+16*(residual[i]-residual[i-1])<0) return 0;
    return 1;
}
static int body_ok(const uint8_t *p)
{
    unsigned size=page_size(p);
    return !memcmp(p+4,"STP",3) && p[7]>='1' && p[7]<='4' && same_unit(p+8) && u32(p+24) &&
           u32(p+32)==crc32(p+4,28) && u32(p+28)==crc32(p+BODY,size) && coefficients_ok(p+BODY,size);
}
static int committed(int i)
{
    const uint8_t *p=page(i);
    return u16(p)==VALID && u16(p+2)==0xffff && body_ok(p);
}
static const uint8_t *payload(void) { return active<0 ? defaults : page(active)+BODY; }
/* These immutable header fields share the same active/default selection. */
static uint32_t active_field(unsigned offset)
{
    if(active>=0)return u32(page(active)+offset);
    return offset==28 ? crc32(defaults,PROFILE_BYTES) : 0;
}
int profile_preview(void) { return trial; }
void profile_end_trial(void)
{
    if(!trial)return;
    dual_load_profile(payload());dual_settings(prior_settings,1);trial=0;
}
void __attribute__((noinline)) profile_poll(void)
{
    /* No ARM may start between the exclusivity check and profile restoration. */
    uint32_t mask=disable_irq(),now=encoder_ticks();
    if(trial && !motion_exclusive() && (int32_t)(now-arm_by)>=0)profile_end_trial();
    restore_irq(mask);
}

/* Keep the caller's FMC lock state and touch only the chosen profile page. */
static volatile uint32_t *const fmc=(volatile uint32_t *)0x40022000u;
static uint32_t unlock(void)
{
    uint32_t locked=fmc[4]&0x80u;
    if(locked){fmc[1]=0x45670123u; fmc[1]=0xcdef89abu;}
    fmc[3]=0x34u;
    return locked;
}
static int finish(uint32_t locked)
{
    int ok=!(fmc[3]&0x14u);
    if(locked) fmc[4]|=0x80u;
    return ok;
}
static int erase(int i)
{
    uint32_t lock=unlock();
    flash_page_erase((uint32_t)page(i));
    if(!finish(lock)) return 0;
    for(unsigned k=0;k<PAGE_BYTES;k+=2) if(u16(page(i)+k)!=0xffff) return 0;
    return 1;
}
static int program(int i,unsigned off,const uint8_t *data,unsigned len)
{
    if((off|len)&1 || off+len>PAGE_BYTES) return 0;
    uint32_t lock=unlock();
    for(unsigned k=0;k<len;k+=2){
        uint16_t value=u16(data+k);
        if(value!=0xffff) flash_write_halfword((uint16_t *)(page(i)+off+k),value);
        if((fmc[3]&0x14u) || u16(page(i)+off+k)!=value){finish(lock);return 0;}
    }
    return finish(lock);
}
static void clear_stage(void) { stage=-1;received=verified=0;transaction=0; }
void profile_boot(void)
{
    static const uint8_t native[]={1,0,6,12,5,12};
    memcpy(defaults,native,sizeof native);
    clear_stage();
    int a=committed(0),b=committed(1);
    active=a ? 0 : -1;
    if(b && (!a || (int32_t)(u32(page(1)+20)-u32(page(0)+20))>0)) active=1;
    previous_valid=a && b;trial=0;
    dual_load_profile(payload());
}

int profile_read(uint8_t address,uint8_t *out,unsigned len)
{
    unsigned size=active<0?PROFILE_BYTES:page_size(page(active));
    if(address==0xa2 && len==40){
        memset(out,0,len);memcpy(out,"SC\1",3);read_uid(out+4);
        put32(out+16,*(volatile const uint32_t *)0x1ffff7e0u);
        out[20]=1;out[21]=1;out[22]=2;out[23]=127 | 128;
        put32(out+24,active_field(20));put32(out+28,6000000);
        out[32]=size&255;out[33]=size>>8;out[34]=PROFILE_CHUNK;out[35]=servo_regs_arr[5];
        /* Studio 0.2.4 accepts v2 profiles only with the original format tag.
         * Expose the newer writer separately until a v3 profile is active. */
        out[36]=size==OBSERVER_BYTES?4:size==MODEL_BYTES?3:2;out[37]=255;
        out[38]=255; /* Bit 6: schema-4 writer; bit 7: DS3 published-planner snapshot. */
        out[39]=1; /* Bit 0: DF42 appends the full signed rotor-map contribution. */
    }else if(address==0xa3 && len==32){
        memset(out,0,len);memcpy(out,"SP\1",3);out[3]=result;
        put32(out+4,active_field(20));
        put32(out+8,active_field(28));
        put32(out+12,last_request);put32(out+16,transaction);
        memcpy(out+20,&received,2);
        out[22]=(stage>=0) | (verified<<1) | (previous_valid<<2) | (trial<<3);out[23]=last_op;
        put32(out+24,active_field(24));if(previous_valid)put32(out+28,u32(page(1-active)+20));
    }else if(address==0xa5)return motion_status(out,len);
    else if(address==0xa6 && len==32){
        static const uint8_t identity[32]=BUILD_IDENTITY;
        memcpy(out,identity,32);
    }else if(address==0xa7 && len==16){
        memcpy(out,"PX\1",4);
        uint32_t staged=stage<0?0:u32(page(stage)+28);
        put32(out+4,trial?staged:(active_field(28)));
        put32(out+8,staged);put32(out+12,active_field(20));
    }else if(address==0xa8)return dual_precision_status(out,len);
    else if(address==0xa9 && (len==16 || len==sizeof route)){
        memcpy(out,&route,len);
    }else if(address==0xaa)return kinematics_read(out,len);
    else if(address==0xab)return encoder_as_read(out,len);
    else if(address==0xac)return dual_observer_status(out,len);
    else if(address>=0xb0){
        unsigned offset=(address-0xb0)*PROFILE_CHUNK;
        if (offset>=size) return -1;
        unsigned expected=size-offset;
        if(len!=(expected>PROFILE_CHUNK?PROFILE_CHUNK:expected))return -1;
        memcpy(out,payload()+offset,len);
    }else return -1;
    return len;
}

static unsigned execute(const uint8_t *p,unsigned len)
{
    if(len<5 || !last_request) return BAD_COMMAND;
    if(servo_regs_arr[40] || motion_exclusive()) return TORQUE_ON;
    if(last_op==BEGIN){
        if(len!=27)return BAD_COMMAND;
        unsigned size=u16(p+21);
        if(size!=PROFILE_BYTES && size!=PRECISION_BYTES && size!=MODEL_BYTES && size!=OBSERVER_BYTES)return BAD_COMMAND;
        if(!same_unit(p+5))return WRONG_UNIT;
        if(u32(p+17)!=active_field(20) || last_request==active_field(24))return STALE;
        if(stage>=0) return last_request==transaction && size==page_size(page(stage)) && u32(p+23)==u32(page(stage)+28)?OK:BUSY;
        int dest=active==0?1:0;
        uint8_t header[32];
        memcpy(header,"STP",3);
        header[3]=size==OBSERVER_BYTES?'4':size==MODEL_BYTES?'3':size==PRECISION_BYTES?'2':'1';
        read_uid(header+4);put32(header+16,active_field(20)+1);
        put32(header+20,last_request);put32(header+24,u32(p+23));put32(header+28,crc32(header,28));
        previous_valid=0;
        if(!erase(dest) || !program(dest,4,header,sizeof header))return FLASH_ERROR;
        stage=dest;transaction=last_request;received=verified=0;
        return OK;
    }
    if(last_op==ROLLBACK){
        if(len!=21 || !same_unit(p+5))return BAD_COMMAND;
        if(stage>=0)return BUSY;
        if(active<0 || u32(p+17)!=active_field(20) || !committed(1-active))return STALE;
        const uint8_t revoked[2]={0,0};
        if(!program(active,2,revoked,2))return FLASH_ERROR;
        profile_boot();return OK;
    }
    if(len==5 && (last_op==VERIFY || last_op==COMMIT) && last_request==active_field(24))return OK;
    if(len==5 && last_op==ABORT && stage<0)return OK;
    if(stage<0 || last_request!=transaction)return STALE;
    if(last_op==CHUNK){
        if(len<9 || len>7+PROFILE_CHUNK)return BAD_CHUNK;
        unsigned offset=u16(p+5),size=len-7;
        if((offset|size)&1 || offset+size>page_size(page(stage)))return BAD_CHUNK;
        if(offset<received) return offset+size<=received && !memcmp(page(stage)+BODY+offset,p+7,size)?OK:BAD_CHUNK;
        if(offset!=received || verified)return BAD_CHUNK;
        if(!program(stage,BODY+offset,p+7,size)){clear_stage();return FLASH_ERROR;}
        received+=size;return OK;
    }
    if(len!=5)return BAD_COMMAND;
    if(last_op==PREVIEW){
        /* VERIFY checked the complete body. CHUNK cannot mutate a verified
         * stage; BEGIN/ABORT clear its proof. Recomputing CRC here can starve
         * an in-flight foreground encoder transaction before ARM. COMMIT
         * still rechecks flash integrity before making the page durable. */
        if(!verified)return BAD_PROFILE;
        if(!trial){dual_settings(prior_settings,0);dual_load_profile(page(stage)+BODY);}
        trial=1;arm_by=encoder_ticks()+12000000;return OK;
    }
    if(last_op==ABORT){profile_end_trial();clear_stage();return OK;}
    if(last_op==VERIFY){
        verified=received==page_size(page(stage)) && body_ok(page(stage));
        return verified ? OK : BAD_PROFILE;
    }
    if(last_op==COMMIT){
        if(!verified || !body_ok(page(stage)))return BAD_PROFILE;
        const uint8_t marker[2]={VALID&255,VALID>>8};
        if(!program(stage,0,marker,2))return FLASH_ERROR;
        previous_valid=active>=0;active=stage;trial=0;clear_stage();dual_load_profile(payload());return OK;
    }
    return BAD_COMMAND;
}
int profile_command(const uint8_t *data,unsigned len)
{
    last_request=len>=5 ? u32(data+1) : 0;
    last_op=len ? data[0] : 0;
    result=execute(data,len);
    return result==OK ? (int)len : -1;
}
