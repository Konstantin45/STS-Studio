"""Bounded ARM comparison against the independent whole-source parser oracle.

The oracle repository is normally the integrated checkout itself. Neither
side opens a device. Test signals are deterministic, not physical evidence.
"""
from pathlib import Path
import argparse
import json
import sys


def verify(repository, core_build, parser_build, output):
    sys.path.insert(0,str(repository.resolve()))
    from research.servoproject_sts.timing_core import Core
    from research.servoproject_sts.test_parser_oracle import Parser
    from unicorn.arm_const import UC_ARM_REG_R0
    core=Core(core_build);original=Parser(parser_build)
    core.step(600,0);core.call('sp_native_reset',1)

    def exchange(packet):
        core.uc.mem_write(0x2003d400,packet)
        core.call('sp_native_exchange',0x2003d400,len(packet),0x2003d500,96)
        count=core.uc.reg_read(UC_ARM_REG_R0)
        if count&0x80000000:return count-0x100000000,b''
        if count>96:raise AssertionError('Unbounded reply')
        return count,bytes(core.uc.mem_read(0x2003d500,count))

    requests=[
        '01df0ac2404001410000425000', # position, velocity, effort
        '013c01c2','013c01c2',       # source sticky effort then disable
        '023b01c2',                 # foreign request preserves global cycle
        '010d07850314041e0528',     # gain setup
        '016d03850307',             # sticky velocity/filter gain fields
    ]
    traces=[]
    for i,hex_request in enumerate(requests):
        core.step(1200+i*600,0)
        packet=bytes.fromhex(hex_request)
        original.execute_packet(packet,require_reply=packet[0]==1)
        count,reply=exchange(packet)
        assert count==len(original.last_reply) and reply==original.last_reply
        traces.append(dict(request=packet.hex(),reply=reply.hex(),bytes=count))
    malformed=[bytes.fromhex('010001c2'),bytes((1,(-1-1-0x3f)&255,1,0x3f))]
    for packet in malformed:
        assert exchange(packet)==(-1,b'')
    packet=bytes.fromhex('013c01c2')
    original.execute_packet(packet)
    assert exchange(packet)==(len(original.last_reply),original.last_reply)
    result=dict(core_elf=core.elf_sha256,original_parser_elf=original.elf_sha256,
                matched_frames=len(traces),malformed_rejected_without_poisoning=True,traces=traces)
    output.write_text(json.dumps(result,indent=2)+'\n')
    print('PASS: 6 whole-parser reply comparisons; checksum/grammar rejection and recovery')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('repository',type=Path)
    p.add_argument('core_build',type=Path);p.add_argument('parser_build',type=Path)
    p.add_argument('output',type=Path);a=p.parse_args()
    verify(a.repository,a.core_build,a.parser_build,a.output)
