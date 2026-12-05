"""Compare native knots with the pinned, unmodified reference interpolator."""
from pathlib import Path
import importlib.util

ROOT=Path(__file__).resolve().parents[2]
RUNTIME=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('source_compile',ROOT/'firmware/tests/test_source_banks.py')
helper=importlib.util.module_from_spec(spec);spec.loader.exec_module(helper)


def main():
    build=ROOT/'build/native-trajectory-test';build.mkdir(parents=True,exist_ok=True)
    source=(RUNTIME/'board_control.c').read_text()
    start=source.index('static void native_reference(uint32_t now)')
    (build/'native_reference_extracted.inc').write_text(source[start:source.index('void board_native_apply(',start)])
    (build/'Arduino.h').write_text('#pragma once\n#include <cstdint>\n#include <cmath>\n#include <tuple>\n#include <algorithm>\nextern uint32_t review_time;\ninline uint32_t micros(){return review_time;}\n')
    control=RUNTIME/'upstream/ArduinoSketch/src/Control'
    native=helper.native_path
    flags=['-std=c++11','-O1','-g','-Wall','-Wextra','-Werror',
           '-fsanitize=address,undefined,float-cast-overflow','-fno-sanitize-recover=all']
    helper.run(['g++',*flags,*['-I'+native(p) for p in (build,RUNTIME,control)],
                native(RUNTIME/'test_native_trajectory.cpp'),native(control/'ReferenceInterpolator.cpp'),
                '-o',native(build/'test')])
    print(helper.run([native(build/'test')]).strip())


if __name__=='__main__':main()
