/* Temporary, isolated-servo provisioning image. No control or sensor code. */
#include "provisioner.h"
#include "lean_sts.h"
#include "payload.h"
#include <string.h>
#define REG(a) (*(volatile uint32_t *)(a))
#define UART ((volatile uint32_t *)0x40004400u)
#define SLOT ((const uint8_t *)PV_BASE)
static struct lean_sts parser;
static uint8_t actual_uid[12],identity[64];
static unsigned window_offset,window_length;
static uint32_t ticks(void)
{
    static uint32_t previous,total;
    uint32_t now=(0u-REG(0xe000e018u))&0xffffffu;
    total+=(now-previous)&0xffffffu;previous=now;return total;
}
static void feed(void){REG(0x40003000u)=0xaaaau;}
static void put32(uint8_t *p,uint32_t v){memcpy(p,&v,4);}
static uint8_t one(void *p){(void)p;return 1;}
static uint8_t zero(void *p){(void)p;return 0;}
static int read_bank(void *unused,uint8_t a,uint8_t *out,unsigned n)
{
    (void)unused;
    if(a==0xa0&&n==64){memcpy(out,identity,64);return n;}
    if(a==0xa2&&n==window_length){memcpy(out,(const void *)(0x08000000u+window_offset),n);return n;}
    if(a>=88||n>88u-a)return -1;
    memset(out,0,n);
    for(unsigned i=0;i<n;i++){
        unsigned reg=a+i;
        if(reg==3)out[i]=9;
        if(reg==4)out[i]=3;
        if(reg==5||reg==8)out[i]=1;
    }
    return n;
}
static bool write_bank(void *unused,uint8_t a,const uint8_t *p,unsigned n,bool apply)
{
    (void)unused;
    if(a==40&&n==1&&!p[0])return true;
    if(a!=0xa1||n!=3||!p[2]||p[2]>120)return false;
    unsigned offset=p[0]|(unsigned)p[1]<<8;
    if(offset>32768u-p[2])return false;
    if(apply){window_offset=offset;window_length=p[2];}
    return true;
}
static bool command(void *unused,uint8_t op,const uint8_t *p,unsigned n)
{
    (void)unused;(void)p;
    if(op!=8||n)return false;
    __asm volatile("dsb":::"memory");REG(0xe000ed0cu)=0x05fa0004u;
    __asm volatile("dsb":::"memory");for(;;){}
}
static const struct lean_sts_io io={one,zero,one,read_bank,write_bank,0,command};

/* Called from reset assembly before .data/.bss, clocks, or any Flash writes. */
void pv_gate_off(void)
{
    REG(0x40021014u)|=1u<<17; /* GPIOA clock */
    REG(0x48000028u)=1u<<6;
    REG(0x48000000u)=(REG(0x48000000u)&~(3u<<12))|(1u<<12);
    REG(0x4002100cu)|=1u<<11; /* TIMER0 held in reset throughout helper. */
}
void SystemInit(void)
{
    REG(0x40021008u)=0x00ff0000u;
    REG(0x40021024u)|=1u;
    REG(0x40021000u)|=1u;
    REG(0x40021000u)&=0xffffu;
    REG(0x40021004u)=10u<<18;
    REG(0x40021000u)|=1u<<24;
    while(!(REG(0x40021000u)&(1u<<25)))feed();
    REG(0x40021004u)|=2;
    while((REG(0x40021004u)&12u)!=8u)feed();
    REG(0xe000ed08u)=0x08000000u;
}
static void transmit(unsigned n)
{
    uint32_t start=ticks();UART[8]=0x40u;UART[0]=(UART[0]&~4u)|8u;
    for(unsigned i=0;i<n;i++){
        while(!(UART[7]&0x80u))if(((ticks()-start)&0xffffffu)>120000u)goto timeout;
        UART[10]=parser.tx[i];
    }
    while(!(UART[7]&0x40u))if(((ticks()-start)&0xffffffu)>120000u)goto timeout;
    UART[0]=(UART[0]&~8u)|4u;
    lean_sts_after_tx(&parser);return;
timeout:
    UART[0]=(UART[0]&~8u)|4u;
    /* Do not reset before a complete ACK. The host may repeat RESET explicitly. */
    parser.reset_after_tx=false;
}
int main(void)
{
    REG(0xe000e010u)=0;REG(0xe000e014u)=0xffffffu;REG(0xe000e018u)=0;REG(0xe000e010u)=1;
    REG(0x40003000u)=0x5555u;REG(0x40003004u)=6;REG(0x40003008u)=150;
    while(REG(0x4000300cu)&3u)feed();feed();REG(0x40003000u)=0xccccu;
    memcpy(actual_uid,(const void *)0x1ffff7acu,12);
    enum pv_result result=pv_apply(SLOT,pv_image,pv_expected_uid,actual_uid,PV_READONLY);
    memcpy(identity,"PV1\0",4);memcpy(identity+4,actual_uid,12);memcpy(identity+16,pv_build_id,16);
    memcpy(identity+32,pv_expected_uid,12);identity[44]=result;identity[45]=PV_READONLY;
    memcpy(identity+48,pv_image+PV_CRC,4);put32(identity+52,pv_crc(SLOT,PV_CRC));
    if(pv_valid(SLOT))memcpy(identity+56,SLOT+4,4);
    put32(identity+60,PV_BASE);
    lean_sts_init(&parser,&io,0,60000); /* 10ms at SysTick's AHB/8 clock. */
    REG(0x48000020u)=(REG(0x48000020u)&~0xf00u)|0x100u;
    REG(0x48000000u)=(REG(0x48000000u)&~0x30u)|0x20u;REG(0x48000008u)|=0x10u;
    REG(0x4002101cu)|=0x20000u;
    UART[0]=0;UART[2]=8;UART[3]=48;UART[8]=0xffffffffu;UART[0]=5; /* 1M, half duplex RX, polling */
    for(;;){
        feed();uint32_t flags=UART[7];
        if(flags&15u){UART[8]=15;parser.phase=0;}
        if(flags&0x20u){
            uint8_t b=UART[9];
            if(!(flags&15u)&&lean_sts_feed(&parser,b,ticks())){
                /* Maintenance is addressed only; no broadcast/sync bus scheduling. */
                uint8_t op=parser.packet[2];
                if(parser.packet[0]!=1||(op!=1&&op!=2&&op!=3&&op!=8)){parser.ready=false;continue;}
                unsigned n=lean_sts_dispatch(&parser);
                if(n)transmit(n);else lean_sts_after_tx(&parser);
            }
        }
    }
}
