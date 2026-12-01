"""Offline-only, nonflashable replacement size experiment; no BIN/ENC output.

Run under WSL with GCC13.2.1. It copies firmware into a temporary directory,
replaces only dual_feedback.c, and retains all transport/sensors/native modes,
old profile handling and safety code. Results are not a functional controller.
"""
from pathlib import Path
import argparse, hashlib, json, re, shutil, subprocess, tempfile

ROOT=Path(__file__).resolve().parents[2]
HERE=Path(__file__).resolve().parent

def run(cmd, **kw):
    return subprocess.run(cmd,check=True,text=True,capture_output=True,**kw).stdout

LEGACY={
    "pid.c": ["position_pid","speed_pid","pid_full_compute","pid_speed_compute","pid_current_compute", "position_planner_step", "position_motion_guard","speed_motion_guard","position_pid_reset","speed_pid_reset"],
    "motion.c":["motion_helper_reset","motion_profile_accel","motion_braking_distance","motion_profile_reverse","motion_profile_forward","motion_profile_update","position_profile_init","motion_profile_ramp","motion_profile_zero"],
}

def replace_functions(path,names):
    text=path.read_text()
    for name in names:
        match=re.search(r"\b"+name+r"\s*\([^;{}]*\)\s*\{",text)
        if not match: raise ValueError((path,name))
        opening=match.end()-1;level=1;end=opening+1
        for token in re.finditer(r"/\*.*?\*/|//[^\n]*|\"(?:\\.|[^\"\\])*\"|'(?:\\.|[^'\\])*'|[{}]",text[end:],re.S):
            if token[0]=="{":level+=1
            elif token[0]=="}":
                level-=1
                if not level:end+=token.end();break
        else: raise ValueError(name)
        return_value="return research_core_call;" if name in ("position_planner_step","motion_braking_distance") else ""
        text=text[:opening]+"{ ++research_core_call;"+return_value+" }"+text[end:]
    path.write_text("extern volatile unsigned research_core_call;\n"+text)

def measure(out, runtime=False,replace_legacy=False,full_gains=False,cpp=None):
    out.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="sts-reference-budget-") as d:
        fw=Path(d)/"firmware"
        shutil.copytree(ROOT/"firmware",fw)
        shutil.copyfile(HERE/"core_absent.c",fw/"src/dual_feedback.c")
        if replace_legacy:
            for name,functions in LEGACY.items():replace_functions(fw/"src"/name,functions)
        if runtime:
            for name in ("runtime.c","runtime.h"):
                shutil.copyfile(HERE/name,fw/"src"/name)
            mf=fw/"Makefile"
            s=mf.read_text().replace("MODULES += kinematics as5600","MODULES += kinematics as5600 runtime")
            s += "\nLDFLAGS += -Wl,-u,sp_step -Wl,-u,sp_init -Wl,-u,sp_load -Wl,-u,sp_timing -Wl,-u,sp_output_map -Wl,-u,sp_pwm_channels -Wl,-u,sp_runtime_state -Wl,-u,sp_layout_sizes\n"
            if full_gains:s += "LDFLAGS += -Wl,-u,sp_select\n"
            mf.write_text(s)
        if cpp:
            proof=json.loads((cpp/'storage-proof.json').read_text())
            mf=fw/'Makefile'
            s=mf.read_text()
            s+='\nOBJECTS += '+' '.join(proof['objects'])+'\n'
            s+='LDFLAGS += -Wl,-u,oracle_init -Wl,-u,oracle_step -Wl,-u,oracle_force -Wl,-u,oracle_seed\n'
            mf.write_text(s)
        # Explicit offline-only space: allow measuring an overflow without
        # creating anything that can be passed to the normal installer.
        ld=fw/"linker/GD32F130C6T.ld"
        ld.write_text(ld.read_text().replace("LENGTH = 0x6800","LENGTH = 0x10000").replace("LENGTH = 4K","LENGTH = 8K"))
        target=out/"obj/sts3215-f6p6.elf"
        p=subprocess.run(["make","-s","-C",str(fw),"-j4",f"OUT={out/'obj'}",str(target)],text=True,capture_output=True)
        (out/"compile.log").write_text(p.stdout+p.stderr)
        p.check_returncode()
        elf=out/"NONFLASHABLE-replacement-budget.elf"
        shutil.copyfile(target,elf)
        shutil.copyfile(target.with_suffix('.map'),out/"NONFLASHABLE-replacement-budget.map")
        symbols=run(["arm-none-eabi-nm","-S","--size-sort",str(elf)])
        (out/"symbols.txt").write_text(symbols)
        sizes=run(["arm-none-eabi-size",str(elf)]).splitlines()[-1].split()
        text,data,bss=map(int,sizes[:3])
        stub=sum(int(m[1],16) for m in re.findall(r"^([0-9a-f]+) ([0-9a-f]+) [tT] (dual_\w+)$",symbols,re.M))
        source_hash=hashlib.sha256()
        for src in sorted((ROOT/"firmware").rglob("*")):
            if src.is_file(): source_hash.update(src.relative_to(ROOT).as_posix().encode()+b"\0"+src.read_bytes())
        result={"functional":False,"runtime_included":runtime,"literal_cpp_storage_overlay":str(cpp) if cpp else None,"on_device_full_gain_calculation":full_gains or bool(cpp),"legacy_loops_replaced":LEGACY if replace_legacy else {},"firmware_source_sha256":source_hash.hexdigest(),"text":text,"data":data,"bss_including_linker_stack_heap":bss,"flash":text+data,"opaque_stub_text":stub,"app_budget_with_two_raw_full_profiles":18432,"excess_before_new_profile_migration":text+data-18432,"elf_sha256":hashlib.sha256(elf.read_bytes()).hexdigest(),"compiler":run(["arm-none-eabi-gcc","--version"]).splitlines()[0]}
        result['ram_excess_including_old_heap_and_stack']=max(0,data+bss-4096)
        result['offline_link_regions_only']={'flash':65536,'ram':8192}
        (out/"result.json").write_text(json.dumps(result,indent=2)+"\n")
        print(json.dumps(result,indent=2))

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("out",type=Path);p.add_argument("--runtime",action="store_true");p.add_argument("--replace-legacy",action="store_true");p.add_argument("--full-gains",action="store_true")
    p.add_argument('--cpp',type=Path)
    a=p.parse_args();measure(a.out.resolve(),a.runtime,a.replace_legacy,a.full_gains,a.cpp.resolve() if a.cpp else None)
