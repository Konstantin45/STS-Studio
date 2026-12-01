/* STS-only board integration. Source controller runs in the foreground;
 * UART IRQ only frames bytes and timestamps the checksum. */
#include "gd32f1x0.h"
#include "lean_board.h"
#include "board_control.h"
#include "cpp_core.h"
#include "profile_wire.h"
#include "profile_validate.h"
#include "flash_store.h"
#include "settings_store.h"
#include "source_banks_sts.h"
#include "build_identity.h"
#include <string.h>

#define REG(a) (*(volatile uint32_t *)(a))
#define UART ((volatile uint32_t *)0x40004400u)
#define TXDMA ((volatile uint32_t *)0x40020044u)
#define PROFILE_BASE 0x08006000u
#define SETTINGS_BASE 0x08007400u
#define ALIGNED __attribute__((aligned(4)))

ALIGNED uint8_t servo_regs_arr[88],encoder_i2c_arr[28],encoder_ctrl_arr[36],i2c_ctrl_arr[48];
volatile uint8_t *const servo_regs=servo_regs_arr;
uint32_t servo_pwm_ticks;
const uint32_t baud_rate_config[]={1000000,10,500000,20,250000,40,128000,78,115200,87,76800,130,57600,174,38400,260};
uint16_t position_lut[32]={592,534,477,423,373,327,286,249,216,188,163,142,123,107,94,82,72,63,56,49,43,39,34,31,27,25,22,20,18,16,15,0};
struct sb_state source_bank;
static struct lean_sts parser;
static struct lean_registers native;
static struct sb_sts_router router;
static struct sp_store profiles;
static struct ns_store settings;
static struct profile_wire profile_endpoint={.store=&profiles};
static const uint8_t build_id[16]=REFERENCE_BUILD_ID;
static uint8_t uid[12];
static bool storage_owned,profile_bound;
static volatile uint8_t wire_busy,tx_done;
static uint16_t tx_length;
static uint32_t tx_due;
static uint16_t calibrated_offset;
void encoder_init(void);

static uint16_t get16(const uint8_t *p){return (uint16_t)(p[0]|p[1]<<8);}
static uint32_t get32(const uint8_t *p){return get16(p)|(uint32_t)get16(p+2)<<16;}

static void release(void *unused)
{
    (void)unused;
    if(source_bank.ready)sb_stop(&source_bank);
    board_release(0,SB_F_RELEASE);servo_regs_arr[40]=native.regs[40]=0;
}
static bool source_owned(void *unused)
{(void)unused;return storage_owned || (source_bank.ready&&!source_bank.stopped);}
static bool released(void *unused){(void)unused;return board_released();}
static bool enter_storage(void *unused)
{
    (void)unused;
    if(storage_owned || !board_released() || source_owned(0) || parser.has_staged)return false;
    storage_owned=true;source_bank.ready=0;board_unbind();profile_bound=false;return true;
}
static bool quiescent(void *unused)
{(void)unused;return storage_owned && board_released() && !source_bank.ready;}
static bool erase_profile(void *unused)
{(void)unused;return reference_flash_erase(PROFILE_BASE,SP_SLOT_BYTES);}
static bool erase_settings(void *unused)
{(void)unused;return reference_flash_erase(SETTINGS_BASE,NS_PAGE_BYTES);}
static bool program_profile(void *unused,unsigned offset,const void *p,unsigned n)
{(void)unused;return reference_flash_program(PROFILE_BASE+offset,p,n);}
static bool program_settings(void *unused,unsigned offset,const void *p,unsigned n)
{(void)unused;return reference_flash_program(SETTINGS_BASE+offset,p,n);}
static void finish_profile(void *unused,const struct sp_profile *p)
{(void)unused;(void)p;storage_owned=false;profile_bound=false;}
static void finish_settings(void *unused,bool valid)
{(void)unused;(void)valid;storage_owned=false;profile_bound=false;}
static bool valid_settings(const uint8_t p[49])
{uint8_t r[88];return lean_registers_decode(r,p);}
static bool persist(void *unused,const uint8_t p[49])
{(void)unused;return ns_store_write(&settings,p);}

static void baud_after_tx(void *unused,uint8_t index)
{
    (void)unused;UART[0]&=~1u;UART[3]=48000000u/baud_rate_config[index*2];UART[0]|=1;
    parser.gap_ticks=LEAN_CLOCK_HZ*20u/baud_rate_config[index*2];
}

/* A bounded session is explicitly prepared by the host before source cycles.
 * Its physical envelope is independent of renewable command leases. */
static bool arm_source(const uint8_t *p,unsigned n)
{
    if(n!=54 || memcmp(p,"ARM1",4) || memcmp(p+4,uid,12) || storage_owned ||
       parser.has_staged || !board_released() || !profiles.valid ||
       get32(p+16)!=sp_store_generation(&profiles))return false;
    uint32_t lease=get32(p+20);
    struct sb_limits l={(int32_t)get32(p+24),(int32_t)get32(p+28),
        (int32_t)get32(p+32),(int32_t)get32(p+36),get32(p+40),get32(p+44),get32(p+48),get16(p+52)};
    if(!lease || lease>LEAN_CLOCK_HZ || !l.current_max_native || l.current_max_native>4095 ||
       l.pwm_max>get16(native.regs+48) || l.sensor_age_ticks>LEAN_CLOCK_HZ/20 ||
       l.current_age_ticks>LEAN_CLOCK_HZ/20)return false;
    source_bank.ready=0;board_unbind();profile_bound=false;
    if(!board_bind(sp_store_active(&profiles),sp_store_generation(&profiles)))return false;
    profile_bound=true;
    struct sb_config c={.generation=sp_store_generation(&profiles),.clock_hz=LEAN_CLOCK_HZ,
        .loop_ticks=sp_cpp_cycle_us()*6u,.max_lease_ticks=lease};
    memcpy(c.uid,uid,12);
    const struct sb_ops ops={board_ticks,board_lock,board_unlock,board_snapshot,
        board_capture_bank,board_receive_bank,board_idle,board_release};
    return sb_init(&source_bank,&c,&l,&ops,0)!=0;
}

static int extension_read(uint8_t address,uint8_t *out,unsigned n)
{
    if(address==0xa0 && n==44){
        memset(out,0,44);memcpy(out,"FW1\0",4);memcpy(out+4,uid,12);memcpy(out+16,build_id,16);
        memcpy(out+32,REFERENCE_BUILD_VERSION,sizeof REFERENCE_BUILD_VERSION);return 44;
    }
    return profile_wire_read(&profile_endpoint,address,out,n);
}
static bool extension_write(uint8_t address,const uint8_t *p,unsigned n)
{
    if(address==PW_COMMAND)return profile_wire_write(&profile_endpoint,p,n);
    return address==0xa4 && arm_source(p,n);
}

static bool command_valid(uint8_t op,const uint8_t *data,unsigned n)
{
    if(op!=11)return true;
    return !source_owned(0) && !parser.has_staged &&
        board_calculate_offset(n ? (int16_t)get16(data):2048,&calibrated_offset);
}
static bool native_command(void *unused,uint8_t op,const uint8_t *data,unsigned n)
{
    (void)unused;(void)data;(void)n;release(0);
    if(op==11){
        uint8_t primary[49];lean_registers_encode(primary,native.regs);
        primary[31]=(uint8_t)calibrated_offset;primary[32]=(uint8_t)(calibrated_offset>>8);
        if(!ns_store_write(&settings,primary))return false;
        native.regs[31]=servo_regs_arr[31]=primary[31];
        native.regs[32]=servo_regs_arr[32]=primary[32];return true;
    }
    if(op==6){
        uint8_t defaults[49]={0};
        defaults[0]=3;defaults[3]=9;defaults[4]=3;defaults[5]=1;defaults[8]=1;
        defaults[11]=255;defaults[12]=15;defaults[13]=70;defaults[14]=140;defaults[15]=60;
        defaults[16]=120;defaults[18]=12;defaults[28]=255;defaults[29]=15;
        return ns_store_write(&settings,defaults);
    }
    __asm volatile("dsb":::"memory");REG(0xe000ed0c)=0x05fa0004u;
    __asm volatile("dsb":::"memory");for(;;){}
}

void lean_deadline_irq(uint32_t now)
{
    if(source_bank.leased && (int32_t)(now-source_bank.deadline)>=0)
        board_release(0,SB_F_LEASE);
}
void lean_deadline_poll(void){if(source_bank.ready)sb_check(&source_bank);}
void lean_profile_poll(void){}
int motion_exclusive(void){return source_owned(0);}

void USART1_IRQHandler(void)
{
    uint32_t flags=UART[7];
    if(flags&0x0fu){UART[8]=0x0f;if(!wire_busy)parser.phase=0;}
    if(flags&0x20u){
        uint8_t byte=(uint8_t)UART[9];
        if(!wire_busy && !(flags&0x0fu) && lean_sts_feed(&parser,byte,encoder_ticks()))wire_busy=1;
    }
    if((flags&0x40u) && (UART[0]&0x40u)){
        /* A new READ can begin immediately after our ACK. Baud adjustment is
         * bounded register I/O; do it before opening the receiver. */
        lean_registers_after_tx(&native);
        UART[0]=(UART[0]&~(0x40u|8u))|4u;UART[8]=0x40u;tx_done=1;
        if(!parser.deferred_instruction)wire_busy=0;
    }
}

static void uart_init(void)
{
    REG(0x48000020)=(REG(0x48000020)&~0xf00u)|0x100u;
    REG(0x48000000)=(REG(0x48000000)&~0x30u)|0x20u;REG(0x48000008)|=0x10;
    REG(0x4002101c)|=0x20000u;
    UART[0]=4;UART[2]=0x88;UART[3]=48000000u/baud_rate_config[native.regs[6]*2];
    UART[8]=0xffffffffu;UART[0]=0x25; /* half duplex, RX byte IRQ, DMA TX */
    NVIC_SetPriority(USART1_IRQn,1);NVIC_EnableIRQ(USART1_IRQn);
}

static void uart_poll(void)
{
    if(tx_done){
        tx_done=0;sb_sts_after_tx(&router);
        if(wire_busy==3)wire_busy=0;
    }
    if(wire_busy==1 && parser.ready){
        if(tx_done)return; /* Finish the preceding reply before dispatching this packet. */
        tx_length=(uint16_t)lean_sts_dispatch(&parser);
        if(!tx_length){sb_sts_after_tx(&router);wire_busy=0;return;}
        uint32_t baud=baud_rate_config[native.regs[6]*2];
        tx_due=parser.received_tick+(uint32_t)native.regs[7]*12u;
        if(parser.scheduled_reply)
            tx_due+=(uint32_t)parser.slot*(parser.read_size+8u)*10u*(LEAN_CLOCK_HZ/baud);
        wire_busy=2;
    }
    if(wire_busy==2 && (int32_t)(encoder_ticks()-tx_due)>=0){
        wire_busy=3;UART[8]=0x40u;
        TXDMA[0]=0;TXDMA[2]=0x40004428u;TXDMA[3]=(uint32_t)parser.tx;TXDMA[1]=tx_length;
        UART[0]=(UART[0]&~4u)|8u|0x40u;TXDMA[0]=0x91u;
    }
}

int main(void)
{
    REG(0x40021014)|=0x00460001u; /* GPIO A/B/F and DMA */
    REG(0x40021010)|=0x00020100u;REG(0x40021010)&=~0x00020100u;
    memcpy(uid,(const void *)0x1ffff7acu,12);
    encoder_bus_init();
    board_init();
    const struct ns_store_io nio={enter_storage,quiescent,erase_settings,program_settings,finish_settings,valid_settings,0};
    ns_store_boot(&settings,(const uint8_t *)SETTINGS_BASE,nio);
    const struct lean_register_io rio={released,source_owned,board_native_snapshot,board_native_validate,
        board_native_apply,persist,release,baud_after_tx,0};
    lean_registers_boot(&native,&settings,rio);memcpy(servo_regs_arr,native.regs,88);
    encoder_init();
    const struct sp_store_io pio={enter_storage,quiescent,erase_profile,program_profile,finish_profile,sp_profile_validate,0};
    sp_store_boot(&profiles,(const uint8_t *)PROFILE_BASE,uid,pio);
    sb_sts_init(&router,&source_bank,&native,&parser,LEAN_CLOCK_HZ*20u/baud_rate_config[native.regs[6]*2],native_command);
    router.extension_read=extension_read;router.extension_write=extension_write;
    router.command_valid=command_valid;
    uart_init();
    REG(0x40003000)=0x5555;REG(0x40003004)=6;REG(0x40003008)=150;
    while(REG(0x4000300c)&3u){}
    REG(0x40003000)=0xaaaa;REG(0x40003000)=0xcccc;
    for(;;){
        REG(0x40003000)=0xaaaa;
        if(encoder_bus_tick())encoder_start_read(encoder_ctrl_arr);
        encoder_read_complete(encoder_ctrl_arr);
        board_poll();uart_poll();
        if(!storage_owned && !profile_bound && profiles.valid && board_released())
            profile_bound=board_bind(sp_store_active(&profiles),sp_store_generation(&profiles));
    }
}
