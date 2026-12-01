"""Offline manager + actual lean STS framing, sanitizer and ARM size check."""
from pathlib import Path
import importlib.util
import sys

ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('source_compile',ROOT/'firmware/tests/test_source_banks.py')
helper=importlib.util.module_from_spec(spec);spec.loader.exec_module(helper)


def main():
    build=Path(sys.argv[1]) if len(sys.argv)>1 else ROOT/'build/protocol-mode-test'
    build.mkdir(parents=True,exist_ok=True)
    files=[helper.native_path(Path(__file__).with_name(name)) for name in
           ('protocol_mode.c','lean_sts.c','test_protocol_mode.c')]
    executable=helper.native_path(build/'protocol_mode_test')
    helper.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-pedantic','-g',
                '-fsanitize=address,undefined','-fno-omit-frame-pointer',*files,'-o',executable])
    print(helper.run([executable]).strip())
    obj=helper.native_path(build/'protocol_mode.o')
    helper.run(['arm-none-eabi-gcc','-std=c11','-mcpu=cortex-m3','-mthumb','-Os','-ffreestanding',
        '-ffunction-sections','-fdata-sections','-Wall','-Wextra','-Werror','-c',files[0],'-o',obj])
    print(helper.run(['arm-none-eabi-size',obj]).strip())


if __name__=='__main__':
    main()
