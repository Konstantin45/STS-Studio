// Offline parser/handler oracle. Original Communication.cpp and original
// DCServoCommunicationHandler bodies execute; actuator methods only log calls.
#include <Arduino.h>
#include <cstdlib>
#include <cstring>
#include <new>
#define private public
#define protected public
#include "Communication/CommunicationHandlers.h"
#undef protected
#undef private

uint32_t fixture_clock=0;
uint8_t fixture_rx[4096],fixture_tx[4096];
unsigned fixture_rx_count=0,fixture_rx_at=0,fixture_tx_count=0;
static Communication* parser;
static DCServoCommunicationHandler* node;
static DCServo* servo;
extern "C" void parser_init_node(unsigned id){
    fixture_clock=fixture_rx_count=fixture_rx_at=fixture_tx_count=0;
    servo=new DCServo;
    node=new DCServoCommunicationHandler((uint8_t)id,std::unique_ptr<DCServo>(servo));
    parser=new Communication(SerialComOptimizer());
    parser->addCommunicationNode(std::unique_ptr<CommunicationNode>(node));
}
extern "C" void parser_init(){parser_init_node(1);}
extern "C" void parser_feed(const uint8_t* bytes,unsigned count){
    if(count>sizeof(fixture_rx))__builtin_trap();
    memcpy(fixture_rx,bytes,count);fixture_rx_count=count;fixture_rx_at=fixture_tx_count=0;
    for(unsigned i=0;i<count*8+32;i++)parser->run();
}
extern "C" void parser_snapshot(int32_t*out){
    unsigned im=0,cm=0;
    for(unsigned i=0;i<16;i++){im|=(unsigned)node->intArrayChanged[i]<<i;cm|=(unsigned)node->charArrayChanged[i]<<i;}
    out[0]=im;out[1]=cm;out[2]=servo->enabled;out[3]=servo->open;
    out[4]=servo->loads;out[5]=servo->ff;out[6]=servo->p;
    out[7]=servo->v;out[8]=servo->filter;out[9]=node->charArray[4];out[10]=node->charArray[5];
    out[11]=fixture_tx_count;
}
extern "C" void parser_reply(uint8_t*out){memcpy(out,fixture_tx,fixture_tx_count);}
extern "C" void parser_metadata(int32_t*out){out[0]=servo->timing_events;out[1]=parser->lastMessageNodeNr;}
extern "C" void* _sbrk(int n){extern char end;static char*p=&end;char*old=p;p+=n;return old;}
extern "C" void _exit(int){for(;;){}}
extern "C" void __cxa_pure_virtual(){__builtin_trap();}
void*__dso_handle;
void*operator new(std::size_t n){return malloc(n);}
void operator delete(void*p)noexcept{free(p);}
namespace std{void __throw_bad_alloc(){__builtin_trap();}void __throw_length_error(const char*){__builtin_trap();}void __throw_bad_array_new_length(){__builtin_trap();}}
