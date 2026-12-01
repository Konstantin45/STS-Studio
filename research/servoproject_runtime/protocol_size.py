"""Relink existing candidate objects for a bounded single-protocol size comparison.

Not a firmware builder: all results remain NONFLASHABLE and lack board glue.
Preserves all full raw table storage budgets and the separate native settings.
"""
from pathlib import Path
import argparse
import hashlib
import json
import subprocess


HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]


def run(budget,out):
    budget=budget.resolve();out=out.resolve();out.mkdir(parents=True,exist_ok=True)
    dual=json.loads((budget/'dual-native/lean-proof.json').read_text())
    native_core=json.loads((budget/'cpp-native/core-proof.json').read_text())
    bank_core=json.loads((budget/'cpp-core-normal/core-proof.json').read_text())
    base=dual['command'];flags=base[1:next(i for i,x in enumerate(base)if x.endswith('.o'))]
    # An unchanged old link helper owns the source-bank board gate. The newer
    # native-table instance is separate so all ordinary STS entry points remain.
    stub=out/'native_state.c'
    stub.write_text('#include "lean_registers.h"\nstruct lean_registers native_registers;\n')
    extra=out/'native_state.o';sb=out/'source_banks.o'
    for src,obj in [(stub,extra),(ROOT/'firmware/reference/source_banks.c',sb)]:
        subprocess.run(['arm-none-eabi-gcc',*flags,'-I'+str(HERE),'-I'+str(ROOT/'firmware/reference'),'-c',str(src),'-o',str(obj)],check=True)
    results=[]
    for kind in ['dual','sts_only','source_only']:
        command=list(base)
        if kind=='sts_only':
            command=[x for x in command if x not in native_core['objects'] and not x.startswith('-Wl,-u,sp_native_')]
            command[1:1]=bank_core['objects']
            command=[str(budget/'lean-normal/link_support.o')if x==str(budget/'dual-native/link_support.o')else x for x in command]
            roots=['sp_cpp_capture_bank','sp_cpp_receive_bank','sb_init','sb_write','sb_read','sb_check','sb_stop','sb_output_cap_now','source_bank']
            command=[x for x in command if x not in ['-Wl,-u,source_deadline','-Wl,-u,source_leased']]
            command[1:1]=[str(extra),str(sb),*['-Wl,-u,'+r for r in roots]]
        elif kind=='source_only':
            command=[x for x in command if not x.endswith('/lean_sts.o') and not x.startswith('-Wl,-u,lean_sts_') and x!='-Wl,-u,serial_parser']
            # Preserve native persistent settings decode/encode for startup and
            # future configuration storage, but not the STS control-table API.
            command=[x for x in command if not x.startswith('-Wl,-u,lean_registers_')or x in ['-Wl,-u,lean_registers_decode','-Wl,-u,lean_registers_encode']]
            command=[x for x in command if x!='-Wl,-u,native_registers']
        target=out/kind;target.mkdir(exist_ok=True)
        elf=target/'NONFLASHABLE.elf'
        command[command.index('-o')+1]=str(elf)
        command=[('-Wl,-Map,'+str(target/'NONFLASHABLE.map'))if x.startswith('-Wl,-Map,')else x for x in command]
        subprocess.run(command,check=True)
        report=subprocess.check_output(['arm-none-eabi-size',str(elf)],text=True)
        text,data,bss=map(int,report.splitlines()[-1].split()[:3])
        symbols=subprocess.check_output(['arm-none-eabi-nm','-S',str(elf)],text=True)
        (target/'symbols.txt').write_text(symbols)
        row=dict(protocol=kind,flash=text+data,bss_without_stack=bss,data=data,
                 application_budget=23552,remaining=23552-text-data,
                 total_with_one_profile_settings_boot=text+data+5120+2048+2048,
                 nonflashable=True,complete_application=False,
                 source_bank_guard_included=(kind=='sts_only'),
                 sha256=hashlib.sha256(elf.read_bytes()).hexdigest(),command=command,
                 missing=list(dual['missing']))
        if kind!='dual':
            row['missing']=[x for x in row['missing']if x!='dual bus arbiter and mode manager']
        if kind=='source_only':row['missing'].append('half-duplex shared-bus arbiter')
        if kind=='sts_only':
            row['missing']=[x for x in row['missing']if not x.startswith('board safety dispatch')]
        if kind=='source_only':
            row['limitations']=['No ordinary STS compatibility or native control-table protocol.',
                                 'Settings decode/encode retained; physical EEPROM side effects still absent.',
                                 'Missing output-edge safeguards, scheduler, PWM/ADC IRQ, profile wire and validation.']
        if kind=='sts_only':
            row['limitations']=['Retains source-bank calibration transport and its guard; source-only/dual still lack equivalent board safety.',
                                 'Native register/EEPROM physical callbacks and other application glue remain absent.']
        (target/'receipt.json').write_text(json.dumps(row,indent=2)+'\n')
        results.append(row)
        print({k:v for k,v in row.items()if k in ['protocol','flash','remaining','bss_without_stack','total_with_one_profile_settings_boot']})
    (out/'comparison.json').write_text(json.dumps(results,indent=2)+'\n')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('budget',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();run(a.budget,a.out)
