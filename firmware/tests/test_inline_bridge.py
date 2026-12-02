"""Offline proof against the actual pinned C3 reply-boundary implementation.

Run: python firmware/tests/test_inline_bridge.py PATH_TO_STS_BENCH_ADAPTER
No serial import, hardware access, or changes to the adapter checkout.
"""
import hashlib
from pathlib import Path
import subprocess
import sys

from test_source_banks import ROOT, native_path, run

COMMIT='7ea2d9feddd89f60aaed8c0fd70757f967dbf76f'
HEADER_SHA256='0ee722dad74d328ff49d94512bd4d3e2fac3b767afd8e3d5beccd9964176d438'
HARNESS=r'''
#include "native_transport.h"
#include <cassert>
#include <cstdio>
#include <vector>
static std::vector<uint8_t> packet(uint8_t id,uint8_t op,unsigned bytes) {
    std::vector<uint8_t> p(bytes+6,0);
    p[0]=p[1]=255;p[2]=id;p[3]=bytes+2;p[4]=op;
    unsigned sum=0;for(unsigned i=2;i<p.size()-1;i++)sum+=p[i];
    p.back()=~sum;return p;
}
int main() {
    auto request=packet(1,3,85); // Address plus AE84: 91-byte request.
    auto receipt=packet(1,0,120);
    ReplyBoundary boundary(request.data(),request.size());
    assert(!boundary.readRequest&&!boundary.done());
    assert(boundary.waitMicros(1000000)==12000);
    auto foreign=packet(2,0,120),corrupt=receipt;corrupt.back()^=1;
    for(auto byte:foreign)boundary.put(byte);
    for(auto byte:corrupt)boundary.put(byte);
    assert(!boundary.done());
    for(unsigned i=0;i<receipt.size();i++) {
        boundary.put(receipt[i]);assert(boundary.done()==(i==receipt.size()-1));
    }
    // relayReply stages UART chunks of at most96; backpressure loses no suffix.
    PendingHostBytes pending;std::vector<uint8_t> host;
    for(unsigned offset=0;offset<receipt.size();) {
        unsigned count=receipt.size()-offset;if(count>96)count=96;
        pending.stage(receipt.data()+offset,count);
        while(!pending.drain([&](const uint8_t *p,size_t n) {
            if(n>7)n=7;
            host.insert(host.end(),p,p+n);return n;
        })) {}
        offset+=count;
    }
    assert(host==receipt);
    for(uint8_t error:{0,0x40}) {
        ReplyBoundary short_reply(request.data(),request.size());
        for(auto byte:packet(1,error,0))short_reply.put(byte);
        assert(short_reply.done()); // Native ACK and protocol rejection still end a reply.
    }
    puts("PASS pinned C3: AE91/receipt126, checksum, fragmentation, backpressure, native ACK and NACK");
}
'''

def main():
    raw=subprocess.check_output(['git','-C',sys.argv[1],'show',COMMIT+':src/native_transport.h'])
    assert hashlib.sha256(raw).hexdigest()==HEADER_SHA256
    build=ROOT/'build/inline-bridge';build.mkdir(parents=True,exist_ok=True)
    (build/'native_transport.h').write_bytes(raw)
    source=build/'inline_bridge.cpp';source.write_text(HARNESS,encoding='utf-8')
    executable=native_path(build/'inline_bridge')
    run(['c++','-std=c++11','-Wall','-Wextra','-Werror','-pedantic','-fsanitize=address,undefined',
         native_path(source),'-o',executable])
    print(run([executable]).strip())
    print('Header SHA256:',HEADER_SHA256)

if __name__=='__main__':main()
