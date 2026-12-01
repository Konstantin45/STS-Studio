/* Shared 400 kHz angle acquisition for the GD32 position controller. */
#include "encoder_bus.h"
#include "kinematics.h"
#include "servo_types.h"
#include "dual_feedback.h"
#include "cal_motion.h"
#include "profile.h"
#include "as5600.h"
#include <string.h>

enum phase { IDLE, BUS_FREE, START_WRITE, SLAVE_WRITE, REGISTER_SENT,
             START_READ, SLAVE_READ, BYTE_READY, STOPPED };
/* SysTick runs at HCLK/8. The foreground samples it more often than its
 * 2.8 s wrap period. All elapsed and deadline arithmetic is wrap-safe. */
enum { CLOCK_HZ = 6000000, STOCK_PERIOD = CLOCK_HZ/1000,
       MOTOR_PERIOD = CLOCK_HZ/2000, TIMEOUT = CLOCK_HZ/1000 };
static volatile uint32_t *const systick = (volatile uint32_t *)0xe000e010;
struct timing { uint32_t count, errors, latest, max_gap; };
static __attribute__((section(".bss.encoder_state"))) struct timing motor, stock;
static __attribute__((section(".bss.encoder_state"))) volatile uint32_t cycles;
static __attribute__((section(".bss.encoder_state"))) uint32_t origin_counter, stock_due, motor_due;
static __attribute__((section(".bss.encoder_state"))) volatile uint32_t pwm_changed_at, pwm_sequence;
static __attribute__((section(".bss.encoder_state"))) volatile int16_t applied_pwm,lowest_pwm,highest_pwm;
static __attribute__((section(".bss.encoder_state"))) volatile uint32_t pwm_area;
static __attribute__((section(".bss.encoder_state"))) uint32_t previous_area;
struct motor_drive_interval motor_drive;
static __attribute__((section(".bss.encoder_state"))) uint8_t stock_pending, valid_output;
/* ISR reads the last published 32-bit time, without changing the epoch. */
static inline uint32_t clock_sample(void)
{
    uint32_t base=cycles;
    return base + ((origin_counter - systick[2] - base) & 0xffffff);
}
static uint32_t clock_now(void)
{
    return cycles=clock_sample();
}
uint32_t encoder_ticks(void){return clock_sample();}
void encoder_pwm_update(void)
{
    motion_deadline_irq(clock_sample());
    volatile uint32_t *timer=(volatile uint32_t *)TIMER0_BASE;
    int16_t value=0;
    if (*(volatile uint32_t *)(GPIOA_BASE+0x14) & (1u<<6))
        value=(int16_t)((int)timer[0x3c/4]-(int)timer[0x34/4]);
    if (value!=applied_pwm) {
        uint32_t now=clock_sample();
        pwm_area+=(uint32_t)(int32_t)applied_pwm*(now-pwm_changed_at);
        applied_pwm=value;
        pwm_changed_at=now;
        if(value<lowest_pwm)lowest_pwm=value;
        if(value>highest_pwm)highest_pwm=value;
        ++pwm_sequence;
    }
}
/* Called with timer IRQs masked at the same edge as the MT6701 acquisition.
 * Modular PWM*tick area remains exact through both counters' wrap. */
void encoder_capture_drive(uint32_t now,uint32_t interval)
{
    uint32_t area=pwm_area+(uint32_t)(int32_t)applied_pwm*(now-pwm_changed_at);
    motor_drive.mean=interval && interval<=9000 ? (int32_t)(area-previous_area)/(int32_t)interval:0;
    motor_drive.low=lowest_pwm;motor_drive.high=highest_pwm;
    lowest_pwm=highest_pwm=applied_pwm;
    previous_area=area;
}

void encoder_bus_init(void)
{
    as_boot();
    systick[0] = 0;
    systick[1] = 0xffffff;
    systick[2] = 0;
    systick[0] = 1; /* enable, HCLK/8, no interrupt */
    origin_counter = systick[2];
    motor_due = MOTOR_PERIOD/2;
}

static void successful(struct timing *sensor, uint32_t now)
{
    uint32_t gap = now - sensor->latest;
    if (sensor->count && gap > sensor->max_gap) sensor->max_gap = gap;
    sensor->latest = now;
    ++sensor->count;
}

/* Skip expired slots after a stall rather than issuing a burst. */
static uint32_t advance(uint32_t deadline, uint32_t now, uint32_t period)
{
    uint32_t late = now - deadline;
    return now + period - (late < period ? late : late % period);
}
enum { START = 1<<8, STOP = 1<<9, ACK = 1<<10, POS = 1<<11 };
static volatile uint32_t *const bus = (volatile uint32_t *)I2C0_BASE;
extern uint8_t encoder_i2c_arr[];
extern void i2c_master_reset(uint8_t *);
extern void i2c_start_reinit(uint8_t *);
static __attribute__((section(".bss.encoder_state"))) enum phase phase;
static __attribute__((section(".bss.encoder_state"))) uint8_t reg, high, low;
volatile uint32_t encoder_output_error;
extern void i2c_service_output(uint8_t *state);
static __attribute__((section(".bss.encoder_state"))) uint16_t paired_output;
uint16_t encoder_as_raw;
static __attribute__((section(".bss.encoder_state"))) uint32_t started, total_motor, last_diagnostic;
static __attribute__((section(".bss.encoder_state"))) uint16_t previous_motor;
int encoder_health(uint32_t now,uint16_t *raw,uint32_t *m,uint32_t *o,uint32_t *oldest)
{
    *raw=paired_output;*m=motor.errors;*o=stock.errors;
    uint32_t age=now-motor.latest;
    if(now-stock.latest>age)age=now-stock.latest;
    *oldest=now-age;
    return motor.count && stock.count && age<12000;
}
uint16_t encoder_motor_angle(void) { return previous_motor; }
int encoder_output_fresh(void) { return stock.count && encoder_ticks()-stock.latest < 12000; }
extern uint8_t servo_regs_arr[];

int encoder_as_read(uint8_t *out,unsigned len)
{
    return as_read(out,len,stock.latest,encoder_as_raw);
}
int encoder_as_complete(uint8_t reg,uint16_t value)
{
    if (stock_pending!=2) return 0;
    uint32_t mask;
    __asm volatile ("mrs %0,primask\n\tcpsid i":"=r"(mask)::"memory");
    uint32_t now=clock_now();
    as_complete(now-started<TIMEOUT/2 ? reg : 0,value,now);
    stock_pending=0;
    __asm volatile ("msr primask,%0"::"r"(mask):"memory");
    return 1;
}

static void output_timeout(unsigned state)
{
    encoder_output_error=(2u<<24) | (state<<16) | (uint16_t)bus[5];
    bus[1]&=~0x700u;
    encoder_i2c_arr[0]=7;
}

int encoder_bus_output_sample(uint16_t output_counts)
{
    uint32_t mask;
    __asm volatile ("mrs %0,primask\n\tcpsid i":"=r"(mask)::"memory");
    uint32_t now=clock_now();
    int accepted=!stock_pending || now-started<TIMEOUT;
    if(!accepted){
        output_timeout(6); /* Ordinary failed-transfer recovery, no publication. */
    }else{
        successful(&stock,now);
        paired_output=output_counts;
        encoder_as_raw=encoder_output_reversed ? 4095-output_counts : output_counts;
    }
    __asm volatile ("msr primask,%0"::"r"(mask):"memory");
    if(!accepted)return 0;
    kinematics_sample(1,stock.latest,output_counts);
    dual_output_sample(stock.latest);
    stock_pending = 0;
    valid_output = 1;
    return 1;
}

static void abandon(uint32_t now)
{
    /* Restore the stock peripheral setup on NACK, stuck BUSY or timeout.
     * Retry in the next ordinary motor slot. A due output acquisition still
     * takes priority; failures publish no new sample or timestamp. */
    i2c_master_reset(encoder_i2c_arr);
    i2c_start_reinit(encoder_i2c_arr);
    ++motor.errors;
    dual_output_reset();
    motor_due = now + MOTOR_PERIOD;
    phase = IDLE;
}

int encoder_bus_tick(void)
{
    uint32_t now = clock_now();
    kinematics_watch_output(now);
    motion_poll();
    profile_poll();
    dual_watch(now);
    if (stock_pending) {
        volatile uint8_t *state = encoder_i2c_arr;
        if (*state == 0) {
            /* encoder_read_complete consumed an error or invalid angle. */
            if (stock_pending==1) {
                ++stock.errors;
                dual_output_reset();
                stock_due=now+STOCK_PERIOD;
            }
            stock_pending = 0;
        } else {
            if (*state < 6 && now-started >= (stock_pending==2 ? TIMEOUT/2 : TIMEOUT)) {
                uint32_t mask;
                __asm volatile ("mrs %0, primask\n\tcpsid i" : "=r"(mask) :: "memory");
                if (*state < 6) {
                    output_timeout(*state);
                }
                __asm volatile ("msr primask, %0" :: "r"(mask) : "memory");
            }
            /* An interrupt can still be pending when its old event has cleared.
             * Complete that transfer in foreground with the same deadline. */
            if (*state>0 && *state<6 && !(bus[1]&0x200u))
                i2c_service_output(encoder_i2c_arr);
            return 0;
        }
    }
    if (phase == IDLE) {
        if ((int32_t)(now-stock_due) >= 0) {
            if ((bus[0]&STOP) || (bus[6]&2u)) {
                /* Start the normal bounded transfer if the controller gets stuck;
                 * its elapsed deadline and the independent freshness guard still apply. */
                if (now-stock_due<TIMEOUT) return 0;
            }
            stock_due = advance(stock_due, now, STOCK_PERIOD);
            stock_pending = 1;
            encoder_i2c_arr[EI2C_REG_ADDR]=0x0c;
            started = now;
            return 1;
        }
        if (!valid_output) return 0;
        int32_t motor_slack=(int32_t)(motor_due-now);
        /* A 2-byte diagnostic read takes ~115 us. Under closed-loop load the
         * motor can occupy every ordinary slack window. At most once per 3 ms,
         * let a requested read delay one motor acquisition while its previous
         * sample is under 0.5 ms old. A due output sample always goes first. */
        if ((motor_slack>900 || (now-last_diagnostic>=3*STOCK_PERIOD && now-motor.latest<MOTOR_PERIOD)) &&
            stock_due-now>900 && !(bus[0]&STOP) && !(bus[6]&2u)) {
            uint32_t mask;
            __asm volatile ("mrs %0,primask\n\tcpsid i":"=r"(mask)::"memory");
            /* Refresh the clock after masking: a UART renewal may have just
             * advanced last_trial beyond this tick's initial timestamp. */
            unsigned r=as_next(clock_now());
            __asm volatile ("msr primask,%0"::"r"(mask):"memory");
            if (r) {
                encoder_i2c_arr[EI2C_REG_ADDR]=r;
                stock_pending=2;
                last_diagnostic=started=now;
                return 1;
            }
        }
        if (motor_slack>0) return 0;
        motor_due = advance(motor_due, now, MOTOR_PERIOD);
        started = now;
        reg = 3;
        phase = BUS_FREE;
    }
    uint32_t flags = bus[5];
    if ((flags & 0x0f00u) || now-started >= TIMEOUT) {
        abandon(now);
        return 0;
    }
    switch (phase) {
    case BUS_FREE:
        if ((bus[0] & STOP) || (bus[6] & 2u)) break;
        /* Stock completion has disabled its event/error interrupts. */
        bus[0] = (bus[0] & ~(POS | ACK)) | START;
        phase = START_WRITE;
        break;
    case START_WRITE:
        if (flags & 1u) { bus[4] = 0x06u << 1; phase = SLAVE_WRITE; }
        break;
    case SLAVE_WRITE:
        if (flags & 2u) { (void)bus[6]; bus[4] = reg; phase = REGISTER_SENT; }
        break;
    case REGISTER_SENT:
        if (flags & 4u) { bus[0] |= START; phase = START_READ; }
        break;
    case START_READ:
        if (flags & 1u) { bus[4] = (0x06u << 1) | 1u; phase = SLAVE_READ; }
        break;
    case SLAVE_READ:
        if (flags & 2u) {
            /* ACK and POS already clear. Clear ADDSEND, then issue STOP
             * before the only byte is received. */
            uint32_t mask;
            __asm volatile ("mrs %0, primask\n\tcpsid i" : "=r"(mask) :: "memory");
            (void)bus[6];
            bus[0] |= STOP;
            __asm volatile ("msr primask, %0" :: "r"(mask) : "memory");
            phase = BYTE_READY;
        }
        break;
    case BYTE_READY:
        if (flags & 0x40u) {
            uint8_t byte = bus[4];
            if (reg == 3) high = byte; else low = byte;
            phase = STOPPED;
        }
        break;
    case STOPPED:
        if ((bus[0] & STOP) || (bus[6] & 2u)) break;
        if (reg == 3) { reg = 4; phase = BUS_FREE; break; }
        {
            uint16_t angle=(uint16_t)((high<<6) | (low>>2));
            int delta=(int)((angle-previous_motor+8192u)&16383u)-8192;
            /* UART IDLE can read DS1/DS2 while this foreground task runs.
             * Publish the phase, unwrapped position, count and completion tick together. */
            uint32_t mask;
            __asm volatile ("mrs %0,primask\n\tcpsid i":"=r"(mask)::"memory");
            now=clock_now();
            if(now-started>=TIMEOUT){
                __asm volatile ("msr primask,%0"::"r"(mask):"memory");
                abandon(now);return 0;
            }
            uint32_t interval=now-motor.latest;
            encoder_capture_drive(now,interval);
            uint32_t prior=motor.count;
            previous_motor=angle;
            total_motor=prior ? total_motor+(uint32_t)delta : angle;
            successful(&motor,now);
            __asm volatile ("msr primask,%0"::"r"(mask):"memory");
            if (prior) dual_motor_sample(now,delta,interval);
            kinematics_sample(0,now,angle);
        }
        phase = IDLE;
        return 0;
    case IDLE: break;
    }
    return 0;
}

/* One current snapshot, assembled on demand. The recorder owns the history. */
int encoder_bus_snapshot(uint32_t addr,uint8_t *out,uint8_t len)
{
    if (addr!=0xa1) return -1;
    /* The extended packets have zero or two extra bytes beyond DS2. */
    if (len!=60 && ((len-70u)&~2u)) return -1;
    uint32_t words[]={ CLOCK_HZ,cycles,motor.count,motor.errors,motor.latest,motor.max_gap,
        stock.count,stock.errors,stock.latest,stock.max_gap,total_motor,
        previous_motor|((uint32_t)paired_output<<16),
        servo_regs_arr[42]|((uint32_t)servo_regs_arr[43]<<8),servo_pwm_ticks };
    memcpy(out,"DS\1",4);
    memcpy(out+4,words,sizeof words);
    if (len!=60) {
        uint32_t mask;
        __asm volatile ("mrs %0, primask\n\tcpsid i" : "=r"(mask) :: "memory");
        uint32_t now=clock_sample(), edge=pwm_changed_at, seq=pwm_sequence;
        int16_t pwm=applied_pwm;
        out[2]=2;
        if (len==72) {
            /* Observe the published native R67 word at this snapshot's clock,
             * not the fractional planner's internal update timestamp. */
            out[2]=3;
            memcpy(out+70,servo_regs_arr+SR_PRESENT_GOAL_LO,2);
        }
        __asm volatile ("msr primask, %0" :: "r"(mask) : "memory");
        memcpy(out+8,&now,4);
        memcpy(out+60,&edge,4);
        memcpy(out+64,&seq,4);
        memcpy(out+68,&pwm,2);
    }
    return len;
}
