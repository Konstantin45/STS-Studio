#define BOARD_CONTROL_TEST
#include "board_control.c"
#include <assert.h>
#include <stdio.h>

struct sb_state source_bank;
uint8_t servo_regs_arr[88],i2c_ctrl_arr[48];
volatile uint32_t adc_temperature_sample;
volatile uint8_t *const servo_regs=servo_regs_arr;
static struct lean_sensor_snapshot measured;
static struct sp_cpp_frame executed;
static struct sp_profile test_profile;
static uint32_t test_tick,loops,version;
static unsigned idle_calls,init_calls;
static uint8_t simulated_temperature=40;
static uint32_t init_ticks;
static float reference_position,observed_velocity;
static struct {uint32_t address,value;} registers[32];
static unsigned register_count;
static uint32_t gate;
static int received_mode;

volatile uint32_t *board_test_register(uint32_t address)
{
    for(unsigned i=0;i<register_count;i++){
        if(registers[i].address==GPIO+0x18){gate|=registers[i].value;registers[i].value=0;}
        if(registers[i].address==GPIO+0x28){gate&=~registers[i].value;registers[i].value=0;}
    }
    if(address==GPIO+0x14)return &gate;
    for(unsigned i=0;i<register_count;i++)if(registers[i].address==address)return &registers[i].value;
    assert(register_count<32);
    registers[register_count].address=address;
    return &registers[register_count++].value;
}
uint32_t encoder_ticks(void){return test_tick;}
void lean_sensor_snapshot(struct lean_sensor_snapshot *s){*s=measured;s->now=test_tick;}
void encoder_pwm_update(void){}
void encoder_acquisition_irq(void){}
void timer0_hw_init(uint8_t *p){assert(p[4]==0xe8 && p[5]==3);}
void i2c_hw_init(uint8_t *p){assert(p[I2C_CURR_CH]==1 && p[I2C_ADC_PA1+7]==7 && p[I2C_ADC_PA3+7]==1 && p[I2C_ADC_PA4+7]==1);}
uint8_t adc_read_voltage(uint8_t *p){return read_word(p+8)/16;}

uint8_t adc_linearize_temp(uint8_t *p,int32_t raw){(void)p;assert(raw>=15 && raw<=592);return simulated_temperature;}
void sp_cpp_init(const struct sp_profile *p,const struct sp_cpp_frame *f,struct sp_cpp_io io)
{
    assert(io.motor_units_per_rev==65536.0f*fabsf(p->output_scaling)/BOARD_GEAR_RATIO);
    assert(io.motor_units_per_rev>0);
    assert(board_released());executed=*f;loops=version=0;++init_calls;test_tick+=init_ticks;
}
bool sp_cpp_healthy(void){return true;}
void sp_cpp_unbind(void){}
void sp_cpp_step(const struct sp_cpp_frame *f){executed=*f;++loops;}
uint32_t sp_cpp_cycle_us(void){return 600;}
uint32_t sp_cpp_loop_count(void){return loops;}
uint32_t sp_cpp_reference_version(void){return version;}
void sp_cpp_capture_bank(void *ctx,uint16_t ints[16],uint8_t chars[16],bool cycle)
{(void)ctx;(void)cycle;memset(ints,0,32);memset(chars,0,16);ints[10]=(uint16_t)(executed.main_position*32);chars[11]=(uint8_t)loops;}
void sp_cpp_receive_bank(void *ctx,const uint16_t ints[16],const uint8_t chars[16],uint16_t im,uint16_t cm)
{(void)ctx;(void)ints;(void)chars;(void)cm;if(im&5)++version;}
void sp_cpp_idle(void *ctx){(void)ctx;++idle_calls;}
void sp_cpp_native_state(float *p,float *v,int *u){*p=executed.output_position;*v=observed_velocity;*u=0;}
void sp_cpp_native_reference(float p,float v,int u,unsigned mode,bool enabled)
{(void)v;(void)u;(void)enabled;reference_position=p;received_mode=(int)mode;}

static void fresh(void)
{
    measured.motor_tick=measured.output_tick=test_tick;
    measured.motor_count=measured.output_count=1;
    while(i2c_ctrl_arr[I2C_WARMUP_CTR])board_adc_sample(3,100,test_tick);
    board_adc_sample(3,112,test_tick);
    board_adc_sample(4,800,test_tick);
    for(unsigned i=0;i<3;i++)board_adc_sample(1,400,test_tick);
}
static void setup(void)
{
    simulated_temperature=40;
    temperature_samples=0;temperature_filter=0;
    init_ticks=0;
    observed_velocity=0;
    memset(&source_bank,0,sizeof source_bank);memset(servo_regs_arr,0,88);
    servo_regs_arr[18]=0x0c;servo_regs_arr[13]=80;servo_regs_arr[14]=100;servo_regs_arr[15]=20;
    servo_regs_arr[11]=255;servo_regs_arr[12]=15;
    servo_regs_arr[80]=2;servo_regs_arr[82]=50;
    write_word(servo_regs_arr+16,1000,0);write_word(servo_regs_arr+48,1000,0);write_word(servo_regs_arr+28,310,0);
    memset(&test_profile,0,sizeof test_profile);
    test_profile.output_scaling=0.0625f;test_profile.maximum_velocity=2000;
    for(unsigned i=0;i<256;i++)test_profile.pwm[i]=(uint16_t)((i*1023+127)/255);
    board_init();test_tick=1000000;fresh();
    assert(MMIO8(0xe000e400u+13)==0x20);
    measured.motor_phase=100;measured.motor_unwrapped=100;
    measured.output_raw=300;measured.output_unwrapped=300;
    assert(board_bind(&test_profile,7));
}

static void check_current_units(void)
{
    setup();
    struct sb_snapshot s;
    const unsigned recorded_raw[]={336,378,1244};
    for(unsigned i=0;i<3;++i){
        assert(board_native_enable(true));
        board_adc_sample(3,recorded_raw[i],test_tick);
        board_snapshot(0,&s);
        assert(s.current_native==(int)(recorded_raw[i]>>2)-25);
        assert(s.current_valid && !s.board_faults && native_enabled);
        assert(current_raw==recorded_raw[i]);
        uint8_t status[22],torque;
        assert(board_native_snapshot(0,status,&torque));
        assert((unsigned)(status[17]|(status[18]<<8))==recorded_raw[i]);
    }
    board_adc_sample(3,(310+25)*4,test_tick);assert(native_enabled);
    board_adc_sample(3,(311+25)*4,test_tick);
    assert(board_released() && (faults&SB_F_CURRENT));
    setup();
    *(int16_t *)(i2c_ctrl_arr+I2C_CURR_BASELINE)=311;
    board_adc_sample(3,0,test_tick);
    assert(current_native==-311 && (faults&SB_F_CURRENT));
    setup();
    write_word(servo_regs_arr+28,4095,0);
    board_adc_sample(3,4095,test_tick);
    assert(board_released() && (faults&SB_F_CURRENT));
    setup();
    board_init();
    for(unsigned i=0;i<16;++i){
        board_adc_sample(3,100,test_tick);
        assert(!current_valid && board_released());
    }
    board_adc_sample(3,112,test_tick);
    assert(current_valid && current_native==3);
}

static void check_temperature_evidence(void)
{
    setup();
    struct sb_snapshot snap;
    board_adc_sample(1,4095,test_tick);board_snapshot(0,&snap);
    assert(snap.temperature_observation==(400u|(4095u<<12)|(40u<<24)));
    assert(!(servo_regs_arr[65]&4)); /* One rail sample is rejected by median3. */
    board_adc_sample(1,4095,test_tick);board_snapshot(0,&snap);
    assert(snap.temperature_observation==(4095u|(4095u<<12)|(40u<<24)));
    assert(servo_regs_arr[65]&4);
    fresh();assert(!(servo_regs_arr[65]&4));
    simulated_temperature=150;board_adc_sample(1,400,test_tick);board_snapshot(0,&snap);
    assert(snap.temperature_observation==(400u|(400u<<12)|(54u<<24)));
    assert(!(snap.alarms&4)); /* One completed hot median does not bypass the EMA. */
    simulated_temperature=81;
    for(unsigned i=0;i<64;i++)board_adc_sample(1,400,test_tick);
    assert((servo_regs_arr[65]&4) && servo_regs_arr[63]==81);
    simulated_temperature=75;
    for(unsigned i=0;i<64;i++)board_adc_sample(1,400,test_tick);
    assert(servo_regs_arr[65]&4); /* Existing five-degree hysteresis is unchanged. */
    simulated_temperature=74;
    for(unsigned i=0;i<64;i++)board_adc_sample(1,400,test_tick);
    assert(!(servo_regs_arr[65]&4));
    /* A genuinely hot boot is not hidden by a cold filter initializer. */
    temperature_samples=0;simulated_temperature=100;
    for(unsigned i=0;i<3;i++)board_adc_sample(1,400,test_tick);
    assert(servo_regs_arr[63]==100 && (servo_regs_arr[65]&4));
    setup();
}

static void check_native_write_cadence(void)
{
    setup();
    uint8_t candidate[88];memcpy(candidate,servo_regs_arr,88);
    candidate[40]=1;write_word(candidate+42,1800,0);write_word(candidate+46,500,0);
    board_native_apply(0,candidate,40,10,LR_CONTROL);
    unsigned initializations=init_calls;
    for(unsigned i=1;i<=300;i++){
        test_tick+=3600;fresh();
        /* A 10.2 ms host update arrives before the 18 ms reference interval. */
        if(i%17==0)board_native_apply(0,candidate,42,2,LR_CONTROL);
        board_poll();
    }
    assert(native_enabled && native_position==385.5f && native_velocity==500);
    assert(reference_position==385.5f && init_calls==initializations);
}

static void check_native_recovery(void)
{
    setup();
    uint8_t candidate[88];memcpy(candidate,servo_regs_arr,88);
    candidate[40]=1;write_word(candidate+42,1800,0);write_word(candidate+46,500,0);
    board_native_apply(0,candidate,40,10,LR_CONTROL);
    board_release(0,SB_F_CLOCK);
    uint8_t status[22],torque;
    assert(board_native_snapshot(0,status,&torque));
    assert(!torque && (status[19]|(status[20]<<8))==SB_F_CLOCK);
    unsigned initializations=init_calls;
    measured.output_unwrapped=measured.output_raw=720;
    measured.motor_unwrapped=2000;
    test_tick+=3600;fresh();board_poll();
    assert(executed.output_position==300); /* Fault keeps the old observer idle. */
    board_native_apply(0,candidate,40,10,LR_CONTROL);
    assert(init_calls==initializations+1 && executed.output_position==720);
    assert(native_enabled && servo_regs_arr[40]==1 && !faults);
    assert(native_position==720 && native_velocity==0 && reference_position==720);
    assert(native_goal==1800);

    board_native_enable(false);
    servo_regs_arr[33]=candidate[33]=3;
    measured.output_unwrapped=measured.output_raw=721;
    test_tick+=3600;fresh();
    board_native_apply(0,candidate,40,10,LR_CONTROL);
    assert(native_goal==2521 && native_position==721);

    board_release(0,SB_F_CURRENT);
    test_tick+=SENSOR_AGE+1;
    initializations=init_calls;
    assert(!board_native_enable(true) && init_calls==initializations && faults);
    fresh();source_bank.leased=1;
    assert(!board_native_enable(true) && init_calls==initializations && faults);
    source_bank.leased=0;
    board_adc_sample(3,2000,test_tick);
    assert(!board_native_enable(true) && init_calls==initializations && faults);
}

static void check_bind_clock(void)
{
    setup();
    init_ticks=7200;
    assert(board_bind(&test_profile,8));
    assert(next_tick==test_tick+3600);
}

static void check_board_fault_snapshot(void)
{
    const uint32_t causes[]={SB_F_CLOCK,SB_F_CURRENT,SB_F_SENSOR,SB_F_RELEASE,
                             SB_F_CLOCK|SB_F_CURRENT};
    struct sb_snapshot snap;
    for(unsigned i=0;i<sizeof(causes)/sizeof(causes[0]);i++){
        setup();board_snapshot(0,&snap);assert(!snap.board_faults);
        board_release(0,causes[i]);board_snapshot(0,&snap);
        assert(snap.board_faults==causes[i] && snap.released);
        board_unbind();board_snapshot(0,&snap);
        assert(snap.board_faults==(causes[i]|SB_F_RELEASE));
    }
}

static unsigned source_snapshots;
static void counted_snapshot(void *ctx,struct sb_snapshot *s)
{++source_snapshots;board_snapshot(ctx,s);}

static void source_session(void)
{
    static const struct sb_ops ops={board_ticks,counted_snapshot,board_capture_bank,
        board_receive_bank,board_idle,board_release};
    struct sb_config config={{0},7,6000000,3600,600000};
    struct sb_limits limits={-100000,100000,-100000,100000,310,18000,18000,120};
    setup();assert(sb_init(&source_bank,&config,&limits,&ops,0));
    source_bank.leased=1;source_bank.deadline=test_tick+600000;
    source_snapshots=0;
}

static void check_uint16_pwm_table(void)
{
    const unsigned caps[]={0,20,300,970,1000};
    for(unsigned shape=0;shape<3;shape++){
        setup();
        for(unsigned i=0;i<256;i++)test_profile.pwm[i]=(uint16_t)(
            shape==0 ? (i==255 ? 1025:(i*1023+127)/255):
            shape==1 ? (i*65535u+127)/255:(i ? 65535:0));
        unsigned previous=0;
        for(unsigned u=0;u<=1023;u++){
            unsigned t=u*255,i=t/1023;if(i>254)i=254;t-=i*1023;
            uint64_t value=((uint64_t)test_profile.pwm[i]*(1023-t)+
                (uint64_t)test_profile.pwm[i+1]*t+511)/1023;
            unsigned expected=(unsigned)((value*1000+511)/1023);
            assert(board_pwm_value(test_profile.pwm,u)==expected && expected>=previous);
            previous=expected;
            for(unsigned c=0;c<sizeof(caps)/sizeof(caps[0]);c++)for(int sign=-1;sign<=1;sign+=2){
                int limited=board_pwm_limit(test_profile.pwm,sign*(int)u,caps[c]);
                unsigned magnitude=(unsigned)(limited<0 ? -limited:limited);
                assert(magnitude<=u && magnitude<=1023);
                assert(board_pwm_value(test_profile.pwm,magnitude)<=caps[c]);
                if(magnitude<u)assert(board_pwm_value(test_profile.pwm,magnitude+1)>caps[c]);
                assert(!limited || (limited<0)==(sign<0));
            }
        }
        assert(previous==(shape ? 64062u:1002u));
        for(unsigned source=0;source<2;source++)for(unsigned saved=0;saved<2;saved++){
            uint16_t table[256];memcpy(table,test_profile.pwm,sizeof table);
            if(source)source_session();else setup();
            memcpy(test_profile.pwm,table,sizeof table);
            if(source)source_bank.limits.pwm_max=saved ? 1000:300;
            else {write_word(servo_regs_arr+48,saved ? 1000:300,0);assert(board_native_enable(true));}
            write_word(servo_regs_arr+16,saved ? 20:1000,0);
            unsigned cap=saved ? 20:300;
            assert(board_output(0,1023,false,false)==0); /* Symmetric bootstrap charge. */
            for(int sign=-1;sign<=1;sign+=2){
                int limited=board_output(0,sign*1023,false,false);
                unsigned a=MMIO(PWM_TIMER+0x34),b=MMIO(PWM_TIMER+0x3c);
                assert(!faults && !source_bank.stopped && !board_released());
                assert(a<=cap && b<=cap && (!a || !b));
                assert(a+b==board_pwm_value(test_profile.pwm,(unsigned)(limited<0 ? -limited:limited)));
                assert(limited>=-1023 && limited<=1023);
            }
        }
    }
    puts("PASS uint16 PWM interpolation, inverse and actual native/source physical caps");
}

static void check_control_cadence(void)
{
    source_session();
    test_tick=next_tick-8;fresh();
    frame.motor_tick=test_tick-18047;frame.output_tick=test_tick-5996;
    loop_tick=test_tick-3592;
    for(unsigned i=0;i<8;i++){
        board_poll();assert(!source_bank.stopped && !source_snapshots && !loops);
        ++test_tick;
    }
    fresh();board_poll();
    assert(source_snapshots==1 && loops==1 && !source_bank.faults);
    assert(frame.motor_tick==measured.motor_tick && loop_tick==test_tick);
    for(unsigned i=0;i<100;i++)board_poll();
    assert(source_snapshots==1 && loops==1);

    for(unsigned reason=0;reason<6;reason++){
        source_session();test_tick=next_tick;fresh();
        uint32_t expected;
        switch(reason){
        case 0:measured.motor_tick=test_tick-18001;expected=SB_F_SENSOR;break;
        case 1:current_tick=test_tick-18001;expected=SB_F_CURRENT;break;
        case 2:source_bank.limits.current_max_native=2;expected=SB_F_CURRENT;break;
        case 3:source_bank.deadline=test_tick;expected=SB_F_LEASE;break;
        case 4:test_tick+=3600;fresh();expected=SB_F_CLOCK;break;
        default:board_release(0,SB_F_CURRENT);expected=SB_F_CURRENT;break;
        }
        board_poll();
        assert(source_snapshots==1 && source_bank.stopped && !source_bank.leased);
        assert(source_bank.faults&expected);
        assert(!loops && board_released());
        assert(!memcmp(source_bank.frozen+108,"FD2\0",4));
    }
}

static void check_native_numbers(void)
{
    setup();
    test_profile.output_scaling=0x1p-24f;
    measured.output_unwrapped=INT32_MAX;measured.output_raw=4095;
    assert(!board_bind(&test_profile,8) && board_released() && (faults&SB_F_PROFILE));

    setup();
    test_profile.output_scaling=0x1p-24f;
    assert(board_bind(&test_profile,8));
    measured.output_unwrapped=INT32_MAX;measured.output_raw=4095;
    uint16_t offset;
    assert(!board_calculate_offset(2048,&offset));
    measured.output_unwrapped=4095;
    assert(board_calculate_offset(2048,&offset) && offset==2047);
    uint8_t status[22],torque;
    observed_velocity=32767;native_position=1000;native_velocity=-1000;
    assert(board_native_snapshot(0,status,&torque));
    assert(signed_word(read_word(status+2),0x8000)==32766);
    assert(signed_word(read_word(status+11),0x8000)==32766);
    assert(signed_word(read_word(status+15),0x8000)==-32766);
    observed_velocity=NAN;
    assert(!board_native_snapshot(0,status,&torque));
    observed_velocity=0;
    executed.output_position=2147483648.0f*native_scale();
    assert(!board_native_snapshot(0,status,&torque));

    setup();
    write_word(servo_regs_arr+31,1,0x800);
    native_position=0.5f;native_velocity=0;
    assert(board_native_snapshot(0,status,&torque));
    assert(signed_word(read_word(status+11),0x8000)==-1); /* Truncate before native offset. */
    board_unbind();measured.output_unwrapped=INT32_MAX;
    assert(board_native_snapshot(0,status,&torque) && read_word(status)==4094);

    setup();
    test_profile.output_scaling=0x1p-24f;
    measured.output_unwrapped=INT32_MIN+1024;measured.output_raw=1024;
    servo_regs_arr[33]=3;
    assert(board_bind(&test_profile,8));
    uint8_t candidate[88];memcpy(candidate,servo_regs_arr,88);
    candidate[40]=1;write_word(candidate+42,-32767,0x8000);
    board_native_apply(0,candidate,40,10,LR_CONTROL);
    assert(native_enabled && native_goal==-8388607*native_scale());
    executed.output_position=2000000000.0f*native_scale();
    assert(board_native_snapshot(0,status,&torque) && read_word(status)==(0x8000|32766));
}

static void check_native_status_layout(void)
{
    setup();
    uint8_t status[22],torque;
    for(int sign=-1;sign<=1;sign+=2){
        observed_velocity=sign*127.75f;
        measured.physical_pwm=-sign*34;
        current_native=sign*3;
        native_velocity=-sign*456;
        assert(board_native_snapshot(0,status,&torque));
        /* Address expectations come from the installed STS host contract. */
        assert(signed_word(read_word(status+2),0x8000)==sign*100); /* R58: trunc(127.75/50)*50 */
        assert(signed_word(read_word(status+4),0x400)==-sign*34); /* R60 PWM */
        assert(signed_word(read_word(status+13),0x8000)==sign*3); /* R69 current */
        assert(signed_word(read_word(status+15),0x8000)==-sign*450); /* R71 planned speed */
        assert(read_word(status+17)==112); /* R73 raw on-phase current */
        assert(read_word(status+19)==0); /* R75 reserved */
    }
}

static void check_native_compatibility(void)
{
    setup();
    uint8_t candidate[88],status[22],torque;
    memcpy(candidate,servo_regs_arr,88);candidate[40]=1;
    assert(board_native_validate(0,candidate,40,1,LR_CONTROL)); /* Retained R82=50. */
    candidate[33]=4;
    assert(!board_native_validate(0,candidate,40,1,LR_CONTROL));
    candidate[33]=servo_regs_arr[33]=3;
    write_word(candidate+31,17,0x800);write_word(servo_regs_arr+31,17,0x800);
    write_word(candidate+42,100,0);write_word(candidate+46,500,0);
    board_native_apply(0,candidate,40,10,LR_CONTROL);
    assert(native_goal==400 && native_position==300);
    assert(board_native_snapshot(0,status,&torque) && read_word(status)==100 && status[10]==1);
    board_native_apply(0,candidate,46,2,LR_CONTROL);
    assert(native_goal==400); /* Speed write must not consume another step. */
    board_native_apply(0,candidate,42,1,LR_CONTROL);
    assert(native_goal==500); /* Even an identical R42 byte is a fresh command. */
    write_word(candidate+42,-100,0x8000);
    board_native_apply(0,candidate,42,2,LR_CONTROL);
    assert(native_goal==400);
    executed.output_position=405;native_position=400;native_velocity=0;
    assert(board_native_snapshot(0,status,&torque) && signed_word(read_word(status),0x8000)==-5);
    assert(status[10]==0);
    observed_velocity=99.999f;
    assert(board_native_snapshot(0,status,&torque) && read_word(status+2)==0 && status[10]==0);
    observed_velocity=-100;
    assert(board_native_snapshot(0,status,&torque) && signed_word(read_word(status+2),0x8000)==-100 && status[10]==1);
    board_native_enable(false);
    observed_velocity=0;
    assert(board_native_snapshot(0,status,&torque) && read_word(status)==0 && status[10]==0);
    candidate[40]=1;
    board_native_apply(0,candidate,40,1,LR_CONTROL);
    assert(native_goal==300); /* Re-enable alone does not replay stale R42. */
    for(unsigned divisor=0;divisor<=100;divisor+=divisor ? 49:1){
        servo_regs_arr[82]=(uint8_t)divisor;
        for(int sign=-1;sign<=1;sign+=2){
            observed_velocity=sign*149.99f;native_velocity=sign*149.99f;
            int expected=(int)(149.99f/(divisor ? divisor:1))*50;
            assert(board_native_snapshot(0,status,&torque));
            assert(signed_word(read_word(status+15),0x8000)==sign*expected);
            assert(signed_word(read_word(status+2),0x8000)==(expected<100 ? 0:sign*expected));
        }
    }
    board_native_enable(false);
    test_profile.output_scaling=0.07f;
    assert(board_bind(&test_profile,8));
    board_native_apply(0,candidate,40,1,LR_CONTROL);
    int32_t initial=native_goal_count;
    write_word(candidate+42,7,0);
    for(int i=1;i<=100;i++){
        board_native_apply(0,candidate,42,2,LR_CONTROL);
        assert(native_goal_count==initial+i*7); /* No float scale round-trip drift. */
    }
}

int main(void)
{
    check_uint16_pwm_table();
    setup();
    assert(current_raw==112 && current_native==3 && current_valid);
    assert(board_output_position(&test_profile,4096)==4096);
    assert(board_output_position(&test_profile,-1)==-1);
    uint16_t encoded;
    assert(board_calculate_offset(2048,&encoded) && encoded==(0x800|1748));
    assert(board_calculate_offset(300,&encoded) && encoded==0);
    assert(!board_calculate_offset(2348,&encoded));
    assert(!board_calculate_offset(4096,&encoded));
    measured.output_unwrapped=measured.output_raw=4090;
    assert(board_calculate_offset(10,&encoded) && encoded==(0x800|16));
    measured.output_unwrapped=measured.output_raw=300;
    test_profile.output[0]=test_profile.output[1]=2;
    assert(board_output_position(&test_profile,0)==-2);
    test_profile.output[0]=test_profile.output[1]=0;
    test_profile.output_scaling=-0.0625f;
    assert(board_output_position(&test_profile,0)==4095.9375f);
    assert(board_output_position(&test_profile,4096)==-0.0625f);
    test_profile.output_scaling=0.0625f;
    struct lean_sensor_snapshot motor={.motor_unwrapped=4*345,.motor_phase=16380};
    struct sp_cpp_frame f=board_frame(&test_profile,&motor,false);
    assert(f.main_position==1 && f.motor_phase4096==4095);
    assert(board_frame(&test_profile,&motor,true).main_position==-1);

    for(unsigned cap=0;cap<=1000;cap+=7)for(int input=-2000;input<=2000;input+=13){
        int limited=board_pwm_limit(test_profile.pwm,input,cap);
        unsigned magnitude=limited<0 ? -limited:limited;
        assert(magnitude<=1023 && board_pwm_value(test_profile.pwm,magnitude)<=cap);
        if(magnitude<1023 && magnitude<(unsigned)(input<0 ? -input:input))
            assert(board_pwm_value(test_profile.pwm,magnitude+1)>cap);
    }
    assert(board_native_enable(true));
    int limited=board_output(0,1023,false,false);
    assert(limited==0 && MMIO(PWM_TIMER+0x34)==970 && MMIO(PWM_TIMER+0x3c)==970);
    assert(MMIO(PWM_TIMER+0x14)==1 && !board_released());
    MMIO(PWM_TIMER+0x14)=0;
    limited=board_output(0,1023,false,false);
    assert(MMIO(PWM_TIMER+0x14)==0); /* Steady drive does not retrigger the timer. */
    assert(!board_calculate_offset(300,&encoded));
    assert(limited<1023 && limited>970 && MMIO(PWM_TIMER+0x34)<=970);
    assert(MMIO(PWM_TIMER+0x3c)==0); /* Native testedboard reverses electrical polarity. */
    board_output(0,-200,false,false);
    assert(MMIO(PWM_TIMER+0x34)==0 && MMIO(PWM_TIMER+0x3c)>0);
    board_output(0,100,false,true);assert(!native_enabled);
    assert(board_native_enable(true));
    assert(board_output(0,0,false,false)==0);
    assert(MMIO(PWM_TIMER+0x34)==970 && MMIO(PWM_TIMER+0x3c)==970);
    assert(board_output(0,0,false,false)==0);
    assert(MMIO(PWM_TIMER+0x34)==0 && MMIO(PWM_TIMER+0x3c)==0);
    board_release(0,0);assert(board_released());
    assert(board_native_enable(true));
    for(unsigned i=0;i<256;i++)test_profile.pwm[i]=100;
    write_word(servo_regs_arr+48,20,0);
    assert(board_output(0,200,false,false)==0 && !native_enabled && (faults&SB_F_PWM));
    setup();

    /* A new acquisition must never relabel the rawMainPos from the old loop. */
    test_tick+=3600;fresh();board_poll();
    uint32_t executed_tick=frame.motor_tick;
    int32_t executed_motor=frame.motor_unwrapped;
    test_tick+=100;measured.motor_tick=test_tick;measured.motor_unwrapped=200;measured.motor_phase=200;
    struct sb_snapshot snap;board_snapshot(0,&snap);
    assert(snap.motor_tick==executed_tick && snap.motor_unwrapped==executed_motor);
    assert(snap.cycle_tick==test_tick);
    uint16_t ints[16]={0};uint8_t chars[16]={0};
    source_bank.sequence=42;board_receive_bank(0,ints,chars,1,0);
    board_snapshot(0,&snap);assert(snap.applied_sequence==0);
    test_tick+=3600;fresh();board_poll();board_snapshot(0,&snap);
    assert(snap.applied_sequence==42 && snap.applied_tick<=snap.loop_tick);
    source_bank.sequence=43;board_receive_bank(0,ints,chars,0,8);
    test_tick+=3600;fresh();board_poll();board_snapshot(0,&snap);
    assert(snap.applied_sequence==42); /* Gain-only does not invent a LOAD. */

    assert(board_native_enable(true));test_tick+=CURRENT_AGE+1;
    assert(board_output(0,100,false,false)==0 && !native_enabled && (faults&SB_F_CURRENT));
    test_tick+=1;fresh();assert(board_native_enable(true));
    board_adc_sample(3,2000,test_tick);assert(!native_enabled && (servo_regs_arr[65]&32));

    setup();
    uint8_t candidate[88];memcpy(candidate,servo_regs_arr,88);
    candidate[40]=1;candidate[33]=4;
    assert(!board_native_validate(0,candidate,40,1,LR_CONTROL));
    candidate[33]=0;write_word(candidate+42,1800,0);write_word(candidate+46,500,0);
    assert(board_native_validate(0,candidate,40,10,LR_CONTROL));
    board_native_apply(0,candidate,40,10,LR_CONTROL);assert(native_enabled);
    for(unsigned i=0;i<30;i++){test_tick+=3600;fresh();board_poll();}
    assert(native_position>300 && native_position<1800 && received_mode==0);
    assert(native_velocity==500);
    candidate[40]=0;board_native_apply(0,candidate,40,1,LR_CONTROL);assert(!native_enabled);
    memset(candidate,0,sizeof candidate); /* Recovery settings may be rewritten while released. */
    assert(board_native_validate(0,candidate,55,1,LR_CONFIG));

    check_native_write_cadence();
    check_current_units();
    check_temperature_evidence();
    check_native_recovery();
    check_bind_clock();
    check_board_fault_snapshot();
    check_control_cadence();
    check_native_numbers();
    check_native_status_layout();
    check_native_compatibility();

    /* The 6 MHz counter wrap must not rewind micros() by ~716 seconds. */
    micro_tick=UINT32_MAX-12;micro_total=1234;micro_remainder=0;
    test_tick=17;assert(board_micros(0)==1239);
    puts("PASS board frames, LUT limiting, acquisition clocks, native refs and physical release");
}
