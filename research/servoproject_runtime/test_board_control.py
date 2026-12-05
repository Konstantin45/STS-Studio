"""Sanitized board logic plus real source-bank guard; never opens hardware."""
from pathlib import Path
import importlib.util
import sys

ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('source_compile',ROOT/'firmware/tests/test_source_banks.py')
helper=importlib.util.module_from_spec(spec);spec.loader.exec_module(helper)


def main():
    build=Path(sys.argv[1]) if len(sys.argv)>1 else ROOT/'build/board-control-test'
    build.mkdir(parents=True,exist_ok=True)
    native=helper.native_path
    includes=['-I'+native(ROOT/'firmware/src'),'-I'+native(ROOT/'firmware/reference'),
              '-I'+native(ROOT/'research/servoproject_runtime')]
    test=native(Path(__file__).with_name('test_board_control.c'))
    executable=native(build/'board_control_test')
    adc=native(build/'current_adc.o')
    helper.run(['cc','-std=c11','-g','-ffunction-sections','-fdata-sections',
                '-fsanitize=address,undefined','-fno-sanitize-recover=all',*includes,
                '-I'+native(ROOT/'firmware/lib/CMSIS'),'-DGD32F1X0_H',
                '-Dadc_read_voltage=unused_voltage','-Dadc_linearize_temp=unused_temperature',
                '-Dadc_temperature_sample=unused_sample',
                '-c',native(ROOT/'firmware/src/adc.c'),'-o',adc])
    helper.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-pedantic','-g',
                '-fsanitize=address,undefined,float-cast-overflow','-fno-sanitize-recover=all',
                '-fno-omit-frame-pointer',*includes,
                test,native(ROOT/'firmware/reference/source_banks.c'),adc,'-Wl,--gc-sections','-lm','-o',executable])
    print(helper.run([executable]).strip())
    obj=native(build/'board_control.o')
    helper.run(['arm-none-eabi-gcc','-std=c11','-mcpu=cortex-m3','-mthumb','-Os','-ffreestanding',
        '-ffunction-sections','-fdata-sections','-Wall','-Wextra','-Werror',*includes,
        '-c',native(Path(__file__).with_name('board_control.c')),'-o',obj])
    print(helper.run(['arm-none-eabi-size',obj]).strip())


if __name__=='__main__':main()
