"""Link actual lean components to expose remaining Flash/RAM capacity.

This is a NONFLASHABLE integration budget, not a complete application: native
register side effects, physical PWM policy, boot and profile wire migration
are still board integration work. All listed real public methods are rooted;
no obsolete control, vtables, PID or planner is linked.
"""
from pathlib import Path
import argparse,hashlib,json,shutil,subprocess
from lean_platform_sources import prepare
from optimization_flags import VARIANTS,apply,c_flags

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]


def build(core,out,normal_optimization=True,variant='oz-release-one'):
    core=core.resolve();out=out.resolve();out.mkdir(parents=True,exist_ok=True)
    source=out/'source';prepare(ROOT/'firmware',source)
    for name in ['profile_store.c','profile_store.h','settings_store.c','settings_store.h','byte_io.h','runtime.h','lean_sts.c','lean_sts.h','lean_registers.c','lean_registers.h']:
        shutil.copyfile(HERE/name,source/name)
    for name in ['source_banks.c','source_banks.h','source_banks_sts.c','source_banks_sts.h','sample_check.h']:
        shutil.copyfile(ROOT/'firmware/reference'/name,source/name)
    router_header=source/'source_banks_sts.h'
    router_header.write_text(router_header.read_text().replace('../../research/servoproject_runtime/',''))
    (source/'link_support.c').write_text('''
#include "source_banks.h"
#include "source_banks_sts.h"
#include "lean_sts.h"
#include "lean_registers.h"
#include "profile_store.h"
#include "settings_store.h"
#include "lean_board.h"
#include "servo_types.h"
// Real component storage, with direct released-only hooks for this budget.
struct sb_state source_bank;
struct sb_sts_router source_router;
struct lean_sts serial_parser;
struct lean_registers native_registers;
struct sp_store profile_store;
struct ns_store native_settings_store;
bool lean_settings_persist(void *unused,const uint8_t primary[49]){
    (void)unused;return ns_store_write(&native_settings_store,primary);
}
uint8_t servo_regs_arr[88],encoder_i2c_arr[28],encoder_ctrl_arr[36],i2c_ctrl_arr[48];
volatile uint8_t *const servo_regs=servo_regs_arr;
uint32_t servo_pwm_ticks;
const uint32_t baud_rate_config[]={1000000,10,500000,20,250000,40,128000,78,115200,87,76800,130,57600,174,38400,260};
const uint16_t position_lut[32]={592,534,477,423,373,327,286,249,216,188,163,142,123,107,92,80,72,63,56,49,43,39,34,31,27,25,22,20,18,16,15,0};
static volatile uint32_t interrupt_fault;
void lean_deadline_irq(uint32_t now){
    if(source_bank.leased && (int32_t)(now-source_bank.deadline)>=0){
        interrupt_fault=SB_F_LEASE;
        *(volatile uint32_t *)(GPIOA_BASE+0x28)=1u<<6;
    }
}
void lean_deadline_poll(void){if(interrupt_fault)sb_stop(&source_bank);else if(source_bank.ready)sb_check(&source_bank);}
void lean_profile_poll(void){ /* Single-slot updates require exclusive released ownership. */ }
int motion_exclusive(void){return source_bank.leased;}
''')
    proof=json.loads((core/'core-proof.json').read_text())
    if proof.get('wire_protocol')!='STS-only':raise ValueError('Active candidate accepts STS-only core objects')
    flags=['-Oz','-mcpu=cortex-m3','-mthumb','-mfloat-abi=soft','-flto','-fno-strict-aliasing','-ffunction-sections','-fdata-sections','-fno-ipa-sra','-fno-ipa-cp','-fno-inline-functions-called-once','-fno-schedule-insns2','-fno-tree-sra','-DGD32F130_150']
    if normal_optimization:
        inherited={'-fno-ipa-sra','-fno-ipa-cp','-fno-inline-functions-called-once','-fno-schedule-insns2','-fno-tree-sra'}
        flags=[f for f in flags if f not in inherited]
    flags=c_flags(apply(flags,variant))
    inc=['-I'+str(source),'-I'+str(ROOT/'firmware/lib/CMSIS'),'-I'+str(ROOT/'firmware/lib/SPL/Include')]
    objects=[Path(p) for p in proof['objects']]
    cfiles=['sensor_bus','sensor_i2c','sensor_output','hardware_init','as5600','adc','profile_store','settings_store','lean_sts','lean_registers','source_banks','source_banks_sts','link_support']
    for name in cfiles:
        obj=out/(name+'.o');objects.append(obj)
        subprocess.run(['arm-none-eabi-gcc',*flags,*inc,'-Wall','-Wextra','-c',str(source/(name+'.c')),'-o',str(obj)],check=True)
    roots=proof['roots']+[
        'sb_init','sb_write','sb_read','sb_check','sb_stop','sb_output_cap_now',
        'sb_sts_init','sb_sts_after_tx','source_router',
        'lean_sts_init','lean_sts_feed','lean_sts_dispatch','lean_sts_after_tx',
        'sp_store_boot','sp_store_generation','sp_store_active','sp_store_status','sp_store_begin','sp_store_chunk','sp_store_commit','sp_store_abort','sp_store_read',
        'ns_store_boot','ns_store_read','ns_store_write','native_settings_store','lean_settings_persist','lean_registers_boot',
        'encoder_bus_init','encoder_bus_tick','encoder_read_complete','encoder_start_read','lean_sensor_snapshot','encoder_pwm_update',
        'SystemInit','timer0_hw_init','encoder_init','usart1_dma_init','i2c_hw_init','update_temperature','adc_read_voltage','adc_read_current',
        'serial_parser','profile_store','source_bank',
        'lean_registers_init','lean_registers_decode','lean_registers_encode','lean_registers_read','lean_registers_write','lean_registers_pending','lean_registers_id','lean_registers_status','lean_registers_reply_level','lean_registers_after_tx','native_registers']
    linker=out/'NONFLASHABLE.ld';linker.write_text((core/'NONFLASHABLE.ld').read_text())
    elf=out/'NONFLASHABLE-lean-components.elf'
    command=['arm-none-eabi-gcc',*flags,*map(str,objects),'-nostartfiles','-specs=nano.specs','-Wl,--gc-sections','-Wl,-T,'+str(linker),'-Wl,-Map,'+str(out/'NONFLASHABLE.map'),*['-Wl,-u,'+r for r in roots],'-lm','-lnosys','-o',str(elf)]
    subprocess.run(command,check=True)
    (out/'symbols.txt').write_text(subprocess.check_output(['arm-none-eabi-nm','-S','-n',str(elf)],text=True))
    size=subprocess.check_output(['arm-none-eabi-size',str(elf)],text=True);print(size)
    text,data,bss=map(int,size.splitlines()[-1].split()[:3])
    missing=['native register/ordinary-settings board side effects','physical PWM mapping/cap and ADC ISR','scheduler/boot/interrupt vectors','profile STS transport and physical Flash driver (no legacy schema migration)','production numerical validator']
    symbols=(out/'symbols.txt').read_text()
    assert 'sp_native_' not in symbols and 'Communication3run' not in symbols
    result={'nonflashable':True,'complete_application':False,'wire_protocol':'STS-only','profile_slots':1,'profile_format':'SP2','ordinary_settings_bytes':1024,'settings_journal_linked':False,'settings_single_record_linked':True,'settings_board_integrated':False,'bootloader_bytes':2048,'variant':variant,'normal_optimization':normal_optimization,'strict_fp':True,'obsolete_controller_linked':False,'text':text,'data':data,'bss_without_stack':bss,'flash':text+data,'application_budget':24576,'missing':missing,'roots':roots,'command':command,'elf_sha256':hashlib.sha256(elf.read_bytes()).hexdigest()}
    (out/'lean-proof.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('core',type=Path);p.add_argument('out',type=Path);p.add_argument('--normal-optimization',action='store_true',default=True);p.add_argument('--variant',choices=VARIANTS,default='oz-release-one');a=p.parse_args();build(a.core,a.out,a.normal_optimization,a.variant)
