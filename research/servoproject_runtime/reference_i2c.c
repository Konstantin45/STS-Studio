/* One peripheral transaction engine; MT uses two one-byte transactions. */
#include "servo_types.h"
#include "encoder_bus.h"
#include "reference_i2c.h"

extern uint8_t encoder_i2c_arr[];
void i2c_master_reset(uint8_t *);
void i2c_start_reinit(uint8_t *);
static volatile uint32_t *const bus=(volatile uint32_t *)I2C0_BASE;
enum { START=1<<8, STOP=1<<9, ACK=1<<10, POS=1<<11 };

/* Byte 3 is receive length, byte 6 slave address, as in the old AS driver. */
static void start(unsigned address,unsigned reg,unsigned bytes)
{
    uint32_t mask;
    asm volatile("mrs %0,primask\n\tcpsid i":"=r"(mask)::"memory");
    uint8_t *p=encoder_i2c_arr;
    p[0]=1;p[3]=bytes;p[4]=0;p[5]=reg;p[6]=address;
    bus[0]=(bus[0]&~(POS|ACK)) | (bytes==2 ? ACK : 0) | START;
    bus[1]|=0x300u;
    asm volatile("msr primask,%0"::"r"(mask):"memory");
}

void lean_i2c_motor_start(unsigned reg) { start(6,reg,1); }

/* Foreground and IRQ share one serialized engine for the current owner. */
static void service(uint8_t *p)
{
    static const uint8_t expected[]={0,1,1,4,2,6,0,0,0x40};
    unsigned state=p[0];
    if(state>=sizeof expected || !expected[state])return;
    uint32_t flags=bus[5];
    if(flags&0xf00u){
        if(p[3]==2)encoder_output_error=(1u<<24)|(state<<16)|(uint16_t)flags;
        p[0]=7;
    }else if(flags&expected[state]){
        switch(state){
        case 1: case 2:
            bus[4]=(p[6]<<1)|(state==2);p[0]+=3;return;
        case 4:
            (void)bus[6];bus[4]=p[5];p[0]=3;return;
        case 3:
            if(p[3]==2){(void)bus[4];bus[0]|=POS;}
            bus[0]|=START;p[0]=2;return;
        case 5:
            if(flags&2u){
                bus[0]&=~ACK;
                /* Restart the ADDSEND clear sequence after the ACK RMW. */
                (void)bus[5];
                (void)bus[6];
                if(p[3]==1){bus[0]|=STOP;p[0]=8;bus[1]|=0x400u;}
                return;
            }
            bus[0]|=STOP;
            p[1]=bus[4];p[2]=bus[4];p[4]=2;break;
        case 8:
            p[1]=bus[4];break;
        }
        p[0]=6;
    }else return;
    bus[1]&=~0x700u;
}

static void service_locked(uint8_t *p)
{
    uint32_t mask;
    asm volatile("mrs %0,primask\n\tcpsid i":"=r"(mask)::"memory");
    service(p);
    asm volatile("msr primask,%0"::"r"(mask):"memory");
}

unsigned lean_i2c_motor_step(void)
{
    service_locked(encoder_i2c_arr);
    unsigned state=encoder_i2c_arr[0];
    if(state==6)encoder_i2c_arr[0]=0;
    return state;
}
unsigned lean_i2c_motor_byte(void) { return encoder_i2c_arr[1]; }
void i2c_service_output(uint8_t *p) { service_locked(p); }
/* encoder_init enables only IRQ23, as on the retained board. */
void I2C0_ER_IRQHandler(void) { i2c_service_output(encoder_i2c_arr); }

void i2c_configure(uint8_t *p)
{
    if(!p[0])start(0x36,0x0c,2); /* AS5600 RAW_ANGLE; no diagnostic/CONF request. */
    else if(++p[EI2C_DATA_IDX]>10)p[0]=7;
}
uint8_t i2c_get_state(uint8_t *p)
{
    /* Only the AS consumer may retire an AS completion or error. MT can
     * finish in IRQ between encoder_bus_tick and encoder_read_complete. */
    if(p[3]!=2)return 0;
    uint8_t state=p[0];
    if(state==6 || state==7){
        p[0]=p[EI2C_DATA_IDX]=0;
        if(state==7){i2c_master_reset(p);i2c_start_reinit(p);}
    }
    return state;
}
uint16_t i2c_read_data(uint8_t *p) { return ((uint16_t)p[1]<<8)|p[2]; }
