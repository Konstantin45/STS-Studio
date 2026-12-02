#include "lean_sts.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

struct fixture {uint8_t id,level,regs[88],writes,validations,pending,command,reply_bytes;bool fail_write,fail_read;struct lean_sts *parser;};
static uint8_t id(void *v){return ((struct fixture *)v)->id;}
static uint8_t status(void *v){(void)v;return 0;}
static uint8_t level(void *v){return ((struct fixture *)v)->level;}
static int read_regs(void *v,uint8_t a,uint8_t *p,unsigned n)
{
    struct fixture *f=v;
    if(f->fail_read)return -1;
    if(a==0xaf&&n==120){for(unsigned i=0;i<n;i++)p[i]=(uint8_t)i;return (int)n;}
    if(a+n>88)return -1;
    memcpy(p,f->regs+a,n);return (int)n;
}
static bool write_regs(void *v,uint8_t a,const uint8_t *p,unsigned n,bool apply)
{
    struct fixture *f=v;
    if(f->fail_write)return false;
    if(a==0xae){
        if(n!=84 || !apply)return false;
        f->writes++;
        if(f->reply_bytes<=LS_REPLY_DATA)
            for(unsigned i=0;i<f->reply_bytes;i++)f->parser->tx[5+i]=(uint8_t)i;
        f->parser->read_size=f->reply_bytes;
        return true;
    }
    if(a==0xa4)return apply&&n==54; /* ARM extension keeps its empty status ACK. */
    if(a+n>88)return false;
    if(apply){f->writes++;memcpy(f->regs+a,p,n);if(a==5)f->id=p[0];}
    else f->validations++;
    return true;
}
static void pending(void *v,bool p){((struct fixture *)v)->pending=p;}
static bool command(void *v,uint8_t op,const uint8_t *p,unsigned n)
{(void)p;(void)n;((struct fixture *)v)->command=op;return !((struct fixture *)v)->fail_write;}
static void init(struct lean_sts *s,struct fixture *f)
{
    memset(f,0,sizeof *f);f->id=1;f->level=1;f->reply_bytes=120;f->parser=s;
    static const struct lean_sts_io io={id,status,level,read_regs,write_regs,pending,command};
    lean_sts_init(s,&io,f,300000);
}
static unsigned frame(uint8_t *dst,uint8_t node,uint8_t op,const uint8_t *p,unsigned n)
{
    dst[0]=dst[1]=255;dst[2]=node;dst[3]=(uint8_t)(n+2);dst[4]=op;
    memcpy(dst+5,p,n);unsigned sum=node+n+2+op;
    for(unsigned i=0;i<n;i++)sum+=p[i];
    dst[n+5]=(uint8_t)~sum;return n+6;
}
static unsigned feed(struct lean_sts *s,const uint8_t *p,unsigned n,uint32_t now)
{
    unsigned ready=0;
    for(unsigned i=0;i<n;i++){bool value=lean_sts_feed(s,p[i],now+i*60);if(value){assert(i==n-1);ready++;}}
    return ready;
}
static unsigned request(struct lean_sts *s,uint8_t node,uint8_t op,const uint8_t *p,unsigned n)
{
    uint8_t packet[260];unsigned len=frame(packet,node,op,p,n);
    if(!feed(s,packet,len,1000))return 0;
    return lean_sts_dispatch(s);
}
static void check_reply(struct lean_sts *s,unsigned length,uint8_t node,unsigned data,uint8_t error)
{
    assert(length==data+6 && length<=sizeof s->tx);assert(s->tx[0]==255&&s->tx[1]==255&&s->tx[2]==node);
    assert(s->tx[3]==data+2&&s->tx[4]==error);
    unsigned sum=0;for(unsigned i=2;i<length;i++)sum+=s->tx[i];assert((sum&255)==255);
}

int main(void)
{
    struct lean_sts s;struct fixture f;uint8_t p[260],wire[260];unsigned n;
    init(&s,&f);
    check_reply(&s,request(&s,1,1,p,0),1,0,0);
    assert(!request(&s,2,1,p,0));
    p[0]=40;p[1]=0xff;p[2]=0xff;p[3]=1;
    check_reply(&s,request(&s,1,3,p,4),1,0,0);assert(f.writes==1&&f.regs[40]==255);
    p[0]=40;p[1]=3;
    check_reply(&s,request(&s,1,2,p,2),1,3,0);assert(s.tx[5]==255&&s.tx[6]==255&&s.tx[7]==1);
    /* Bad checksums and every truncated prefix must never write. */
    p[0]=40;p[1]=1;n=frame(wire,1,3,p,2);wire[n-1]^=1;
    assert(!feed(&s,wire,n,2000)&&f.writes==1);
    wire[n-1]^=1;
    for(unsigned prefix=0;prefix<n;prefix++){
        init(&s,&f);assert(!feed(&s,wire,prefix,3000));assert(f.writes==0);
        uint8_t ping[8];unsigned size=frame(ping,1,1,p,0);
        assert(feed(&s,ping,size,400000));check_reply(&s,lean_sts_dispatch(&s),1,0,0);assert(!f.writes);
    }
    /* Foreign and oversized frames containing FF FF/our valid packet cannot
     * inject commands. The next separately framed request still works. */
    for(unsigned size=12;size<=250;size+=238){
        init(&s,&f);memset(p,0,size);frame(p+2,1,3,(uint8_t[]){40,1},2);
        n=frame(wire,size==12?2:1,3,p,size);
        assert(!feed(&s,wire,n,6000)&&!f.writes);
        check_reply(&s,request(&s,1,1,p,0),1,0,0);
    }
    /* A full binary source request is only legal as addressed immediate WRITE. */
    init(&s,&f);p[0]=0xae;memset(p+1,255,84);
    s.tx[126]=0xa5;s.tx[127]=0x5a;
    check_reply(&s,request(&s,1,3,p,85),1,120,0);assert(f.writes==1);
    assert(s.read_size==120 && !s.scheduled_reply && !lean_sts_dispatch(&s));
    assert(s.tx[124]==119 && s.tx[126]==0xa5 && s.tx[127]==0x5a);
    f.level=0;
    check_reply(&s,request(&s,1,3,p,85),1,120,0);assert(f.writes==2);
    f.fail_write=true;check_reply(&s,request(&s,1,3,p,85),1,0,0x40);f.fail_write=false;
    check_reply(&s,request(&s,1,3,p,1),1,0,0x40);
    check_reply(&s,request(&s,1,3,p,84),1,0,0x40);assert(f.writes==2 && !s.read_size);
    f.reply_bytes=121;
    check_reply(&s,request(&s,1,3,p,85),1,0,0x40);f.reply_bytes=120;
    assert(s.tx[126]==0xa5 && s.tx[127]==0x5a);
    p[0]=0xa4;check_reply(&s,request(&s,1,3,p,55),1,0,0);assert(!s.read_size);
    p[0]=40;p[1]=0;assert(!request(&s,1,3,p,2));
    init(&s,&f);p[0]=0xae;memset(p+1,255,84);
    check_reply(&s,request(&s,1,3,p,85),1,120,0);assert(f.writes==1);
    assert(!request(&s,254,3,p,85)&&f.writes==1);
    check_reply(&s,request(&s,1,4,p,85),1,0,0x40);assert(!s.has_staged);
    p[0]=0xaf;p[1]=120;
    check_reply(&s,request(&s,1,2,p,2),1,120,0);assert(s.tx[124]==119);
    assert(f.writes==1);p[1]=121;
    check_reply(&s,request(&s,1,2,p,2),1,0,0x40);
    /* REG_WRITE does nothing until ACTION; then calls only once. */
    init(&s,&f);p[0]=40;p[1]=1;
    check_reply(&s,request(&s,1,4,p,2),1,0,0);assert(f.pending&&!f.writes&&f.validations==1);
    check_reply(&s,request(&s,1,5,p,0),1,0,0);assert(!f.pending&&f.writes==1);
    request(&s,1,5,p,0);assert(f.writes==1);
    request(&s,1,4,p,2);f.fail_write=true;
    check_reply(&s,request(&s,1,5,p,0),1,0,0x40);assert(!f.pending&&f.writes==1);
    /* SYNC_WRITE validates whole shape/checksum, no early application. */
    init(&s,&f);uint8_t sync[]={40,2,2,0,0,1,7,8,3,0,0};
    assert(!request(&s,254,0x83,sync,sizeof sync));assert(f.writes==1&&f.regs[40]==7&&f.regs[41]==8);
    assert(!request(&s,254,0x83,sync,sizeof sync-1)&&f.writes==1);
    sync[0]=0xae;assert(!request(&s,254,0x83,sync,sizeof sync)&&f.writes==1);
    uint8_t sr[]={40,2,3,4,1,7};
    check_reply(&s,request(&s,254,0x82,sr,sizeof sr),1,2,0);
    assert(s.scheduled_reply&&s.slot==2&&s.read_size==2);
    f.fail_read=true;
    check_reply(&s,request(&s,254,0x82,sr,sizeof sr),1,0,0x40);
    assert(s.scheduled_reply&&s.slot==2&&s.read_size==2);f.fail_read=false;
    sr[4]=2;assert(!request(&s,254,0x82,sr,sizeof sr));
    /* Old ID is used for the acknowledgment of an ID write. */
    init(&s,&f);p[0]=5;p[1]=9;
    check_reply(&s,request(&s,1,3,p,2),1,0,0);assert(f.id==9);
    check_reply(&s,request(&s,9,1,p,0),9,0,0);
    /* Command actions happen after UART TX, even with status replies disabled. */
    init(&s,&f);check_reply(&s,request(&s,1,8,p,0),1,0,0);assert(!f.command);
    lean_sts_after_tx(&s);assert(f.command==8);
    init(&s,&f);f.level=0;assert(!request(&s,1,8,p,0)&&!f.command);
    lean_sts_after_tx(&s);assert(f.command==8);
    init(&s,&f);assert(!request(&s,254,8,p,0)&&!f.command&&!s.reset_after_tx);
    for(unsigned op=6;op<=11;op+=5){
        init(&s,&f);check_reply(&s,request(&s,1,(uint8_t)op,p,0),1,0,0x40);
        lean_sts_after_tx(&s);assert(!f.command&&!s.reset_after_tx);
    }
    /* 32-bit RX timestamp wrap is not a gap or a fresh timestamp rewrite. */
    init(&s,&f);n=frame(wire,1,1,p,0);assert(feed(&s,wire,n,0xfffffff0u));
    assert(s.received_tick==(uint32_t)(0xfffffff0u+(n-1)*60));
    check_reply(&s,lean_sts_dispatch(&s),1,0,0);
    init(&s,&f);assert(!lean_sts_feed(&s,255,10));assert(!lean_sts_feed(&s,255,20));
    n=frame(wire,1,1,p,0);assert(feed(&s,wire,n,1000));assert(s.received_tick==1000+(n-1)*60);
    check_reply(&s,lean_sts_dispatch(&s),1,0,0);
    printf("lean STS parser/dispatch: framing, checksum, binary payload, truncation, isolation, native deferred/sync writes, reply timing: passed; state=%zu bytes\n",sizeof s);
    return 0;
}
