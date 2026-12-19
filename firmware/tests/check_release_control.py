"""Exercise the actual generated release sources with a host compiler."""
from pathlib import Path
import subprocess
import sys
import tempfile


def check(loaded):
    control = loaded / 'Control'
    source = (control / 'DCServo.cpp').read_text()
    def assignment(lhs):
        start = source.index(lhs)
        return source[start:source.index(';', start)+1]
    cpp = r'''
#include <cassert>
#include <algorithm>
#include <cmath>
#include <cstdio>
#define private public
#include "ComplementaryFilter.h"
#undef private
static float schedule(float velRef) {
    float L[6] = {0,0,0,0,0.00000012f,0.03921569f}, backlashControlGain;
    @schedule@
    return backlashControlGain;
}
static float feedbackVelocity(float velRef, float speed) {
    float x[] = {0, speed};
    @feedback@
    return feedback;
}
static float settledOffset(float velRef, float outputError) {
    float outputPosOffset = 0, backlashControlGain = 1;
    @outer@
    return outputPosOffset;
}
int main() {
    for (int sign : {-1,1}) {
        assert(settledOffset(0, sign*0.49f)==0);
        assert(settledOffset(0, sign*0.5f)==-sign*0.5f);
        assert(settledOffset(sign, sign*0.25f)==-sign*0.25f);
        for (int steps : {1, 32, 255, 511, 512, 1024}) {
            ComplementaryFilter f(2060);
            f.lastHighFrqInFixed=0;
            f.setFilterConst(511.0f/512);
            float target = 2060 + sign*steps/512.0f;
            for (int i=0; i<6000; ++i){
                float old=f.get();
                f.update(target,0);
                assert((f.get()-old)*sign>=0 && (target-f.get())*sign>=0);
                assert(std::abs(f.remainder)<512);
            }
            assert(f.get()==target);
            f.set(2060);
            assert(f.remainder==0);
        }
        ComplementaryFilter f(sign>0 ? 4095.75f : 0.25f);
        f.lastHighFrqInFixed=sign>0 ? 4095*512 : 0;
        f.setFilterConst(511.0f/512);
        float target=f.get()+sign;
        for (int i=0; i<800; ++i){
            f.update(target,sign>0 ? 0 : 4095);
            assert(f.get()==target);
        }
        assert(std::abs(schedule(0)-0.0012f)<1e-8f);
        assert(std::abs(schedule(sign*1138)-0.0007180235f)<1e-7f);
        assert(std::abs(schedule(sign*3000)-0.00012f)<1e-8f);
        assert(feedbackVelocity(sign,8*sign)==8*sign);
        assert(feedbackVelocity(0,8*sign)==9*sign);
    }
    puts("PASS: Q9 +/- sub-count convergence and rollover, schedule, hold damping.");
}
'''
    cpp = cpp.replace('@schedule@',assignment('backlashControlGain = L[4]'))
    cpp = cpp.replace('@feedback@',assignment('const float feedback = velRef'))
    cpp = cpp.replace('@outer@',assignment('if (velRef != 0.0f || std::abs(outputError)'))
    with tempfile.TemporaryDirectory() as d:
        test = Path(d)/'control.cpp'
        test.write_text(cpp)
        exe = Path(d)/'test'
        subprocess.run(['g++','-std=c++17','-O2','-fsanitize=undefined','-fno-sanitize-recover',
                        '-I',str(control),str(test),str(control/'ComplementaryFilter.cpp'),'-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)


if __name__ == '__main__':
    check(Path(sys.argv[1]))
