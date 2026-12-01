"""Attribute an ARM ELF's exact Flash load bytes, including LTO inline sites.

Use a same-options -g ELF and --compare the normal ELF. The allocation must be
byte-identical before attribution is accepted. DWARF identifies compiler source
lines, not an independently removable feature cost. No firmware is produced.
"""
from pathlib import Path
from collections import Counter
import argparse,hashlib,json,re,struct,subprocess


def read_elf(path):
    data=path.read_bytes()
    assert data[:7]==b'\x7fELF\x01\x01\x01', 'ELF32 little endian required'
    h=struct.unpack_from('<HHIIIIIHHHHHH',data,16)
    phoff,shoff,phsize,phnum,shsize,shnum,shstr=h[4],h[5],h[8],h[9],h[10],h[11],h[12]
    headers=[struct.unpack_from('<10I',data,shoff+i*shsize) for i in range(shnum)]
    strings=data[headers[shstr][4]:headers[shstr][4]+headers[shstr][5]]
    string=lambda table,n:table[n:table.index(b'\0',n)].decode(errors='replace')
    segments=[struct.unpack_from('<8I',data,phoff+i*phsize) for i in range(phnum)]
    sections=[];symbols=[];image={}
    for sh in headers:
        name=string(strings,sh[0]);kind,flags,vma,offset,size=sh[1:6]
        if flags&2 and kind!=8 and size:
            load=next((p[3]+vma-p[2] for p in segments if p[0]==1 and p[2]<=vma and vma+size<=p[2]+p[4]),None)
            if load is not None and 0x08000000<=load<0x08100000:
                sections.append(dict(name=name,vma=vma,load=load,size=size))
                for i,byte in enumerate(data[offset:offset+size]):
                    assert load+i not in image
                    image[load+i]=byte
        if kind==2:
            st=headers[sh[6]];names=data[st[4]:st[4]+st[5]]
            for pos in range(offset,offset+size,sh[9]):
                n,value,length,info,other,index=struct.unpack_from('<IIIBBH',data,pos)
                if n and length and index<shnum:
                    symbols.append(dict(name=string(names,n),address=value&~1 if info&15==2 else value,size=length,kind=info&15))
    start,end=min(image),max(image)+1
    # ELF load gaps are part of the application span even if no section owns them.
    digest=hashlib.sha256(bytes(image.get(i,0) for i in range(start,end))).hexdigest()
    return sections,symbols,image,digest


def group(file,symbol,section):
    f=file.replace('\\','/').lower()
    if 'profile_validate' in f:return 'Profile numerical validation'
    if any(x in f for x in ('profile_store','settings_store','flash_store')):return 'Flash and persistent stores'
    if 'profile_wire' in f:return 'Profile transaction wire'
    if 'lean_registers' in f:return 'Native STS registers'
    if 'source_banks_sts' in f or 'lean_sts' in f:return 'STS framing and routing'
    if 'source_banks' in f:return 'Atomic source banks and lease checks'
    if 'board_control' in f:return 'Board control and native trajectory'
    if any(x in f for x in ('sensor_bus','sensor_i2c','sensor_output','hardware_init','/as5600','/adc.')):return 'Acquisition and hardware drivers'
    if '/app.c' in f:return 'Application and UART orchestration'
    if 'cpp_core' in f:return 'C++ core adapter and runtime guards'
    if '/control/' in f:return 'Original ServoProject control'
    if '/communication/' in f:return 'Original ServoProject bank handler'
    if '/hardware/' in f:return 'C++ hardware and scheduler seam'
    if 'eigen' in f or '/c++/' in f or '/bits/' in f:return 'Eigen and C++ template support'
    if 'libm/' in f or re.search(r'/(?:[se]f_|s_[a-z])',f) or symbol in ('expf','logf','sqrtf','ceilf','roundf','fminf','fmaxf','finitef','nanf') or symbol.startswith(('__ieee754_','__math_','__fpclassify')):return 'libm float functions'
    if 'libgcc' in f or symbol.startswith('__aeabi_') or symbol in ('__addsf3','__subsf3','__mulsf3','__divsf3'):return 'libgcc software arithmetic'
    if 'newlib' in f or symbol in ('memcpy','memset','memcmp','__errno','_impure_data','_impure_ptr'):return 'C library memory and errno'
    if section=='.isr_vector' or symbol in ('Reset_Handler','SystemInit','Default_Handler') or section.startswith('.ARM.'):return 'Startup and exception metadata'
    if symbol.startswith('_ZTV'):return 'C++ virtual tables'
    if section=='.rodata':return 'Other read-only data'
    if section=='.data':return 'Other initialized data'
    return 'Unattributed code or alignment'


def main(elf,compare,output):
    sections,symbols,image,digest=read_elf(elf)
    if compare:
        old=read_elf(compare)
        assert old[2]==image, 'Debug attribution image differs in allocated bytes'
    functions={}
    for s in symbols:
        if s['kind']==2:functions.setdefault((s['address'],s['size']),s)
    queries=sorted({address for start,size in functions for address in range(start,start+size,2)})
    text=subprocess.check_output(['arm-none-eabi-addr2line','-a','-f','-i','-e',str(elf)],input=''.join(hex(x)+'\n' for x in queries),text=True)
    locations={};current=None
    for line in text.splitlines():
        if re.fullmatch(r'0x[0-9a-fA-F]+',line):current=int(line,16)
        elif current is not None and re.search(r':\d+(?: \(discriminator \d+\))?$',line):
            if not line.startswith('??'):locations[current]=re.sub(r':\d+(?: \(discriminator \d+\))?$','',line)
            current=None # Innermost source location, not the outer caller.
    groups=Counter();files=Counter();function_bytes=Counter();assigned={}
    for section in sections:
        vma,load,size=section['vma'],section['load'],section['size']
        for s in symbols:
            if s['kind'] not in (1,2):continue
            start=max(vma,s['address']);end=min(vma+size,s['address']+s['size'])
            for addr in range(start,end):
                physical=load+addr-vma
                if physical in assigned:continue # Alias symbols are never counted twice.
                file=locations.get(addr-(addr-s['address'])%2,'??') if s['kind']==2 else '??'
                owner=group(file,s['name'],section['name'])
                assigned[physical]=owner;groups[owner]+=1;files[file]+=1
                if s['kind']==2:function_bytes[s['name']]+=1
        for physical in range(load,load+size):
            if physical not in assigned:
                owner=group('??','',section['name']);assigned[physical]=owner;groups[owner]+=1
    span=max(image)+1-min(image);gaps=span-len(assigned)
    groups['Load alignment gaps']+=gaps
    assert sum(groups.values())==span
    result=dict(elf_sha256=hashlib.sha256(elf.read_bytes()).hexdigest(),load_sha256=digest,
                compared_allocated_bytes_identical=bool(compare),flash_span=span,sections=sections,
                groups=[dict(component=k,bytes=v,percent=round(v*100/span,2)) for k,v in groups.most_common()],
                files=[dict(file=k,bytes=v) for k,v in files.most_common()],
                largest_functions=[dict(symbol=k,bytes=v) for k,v in function_bytes.most_common(30)],
                limitations='Line ownership is compiler DWARF attribution, not removable feature cost; in-function literal pools remain attributed with their function; unknown constants are separate.')
    output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:result[k] for k in ('flash_span','compared_allocated_bytes_identical','groups')},indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('elf',type=Path);p.add_argument('--compare',type=Path);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();main(a.elf,a.compare,a.output)
