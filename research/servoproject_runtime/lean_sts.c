#include "lean_sts.h"
#include <string.h>

void lean_sts_init(struct lean_sts *s,struct lean_sts_io io,uint32_t gap)
{
    memset(s,0,sizeof *s);s->io=io;s->gap_ticks=gap;
}

bool lean_sts_feed(struct lean_sts *s,uint8_t b,uint32_t now)
{
    if(s->ready||s->deferred_instruction)return false;
    if(s->phase&&s->gap_ticks&&now-s->last_tick>s->gap_ticks)s->phase=0;
    uint32_t previous_tick=s->last_tick;
    s->last_tick=now;
    switch(s->phase){
    case 0: if(b==255){s->phase=1;s->frame_tick=now;}break;
    case 1: s->phase=b==255?2:0;break;
    case 2:
        if(b==255){s->frame_tick=previous_tick;break;}
        s->own_id=s->io.id(s->io.context);s->packet[0]=b;s->sum=b;s->phase=3;break;
    case 3:
        if(b<2){s->phase=0;break;}
        s->packet[1]=b;s->sum+=b;s->used=2;s->left=b;
        s->skip=b>LS_PACKET_BYTES-4||(s->packet[0]!=s->own_id&&s->packet[0]!=254);
        s->phase=4;break;
    default:
        if(!s->skip)s->packet[s->used++]=b;
        s->sum+=b;
        if(!--s->left){
            s->phase=0;
            if(!s->skip&&s->sum==255){s->ready=true;s->received_tick=now;return true;}
        }
    }
    return false;
}

static unsigned reply(struct lean_sts *s,unsigned n,uint8_t error)
{
    uint8_t *p=s->tx;unsigned sum=0;
    p[0]=p[1]=255;p[2]=s->own_id;p[3]=(uint8_t)(n+2);
    p[4]=s->io.status(s->io.context)|error;
    for(unsigned i=2;i<n+5;i++)sum+=p[i];
    p[n+5]=(uint8_t)~sum;
    return n+6;
}

static bool native_range(uint8_t address,unsigned n)
{return n&&address<LS_NATIVE_BYTES&&n<=(unsigned)LS_NATIVE_BYTES-address;}

static bool write(struct lean_sts *s,uint8_t address,const uint8_t *p,unsigned n,bool apply)
{return s->io.write&&s->io.write(s->io.context,address,p,n,apply);}

unsigned lean_sts_dispatch(struct lean_sts *s)
{
    if(!s->ready)return 0;
    s->ready=false;s->scheduled_reply=false;s->slot=s->read_size=0;
    const uint8_t *p=s->packet+3;
    unsigned n=s->packet[1]-2;uint8_t op=s->packet[2],error=0;
    bool broadcast=s->packet[0]==254,extension_reply=false;
    switch(op){
    case 1: /* PING */
        if(n)break;
        if(broadcast){s->scheduled_reply=true;s->slot=s->own_id;}
        return reply(s,0,0);
    case 2: /* READ */
    case 0x82: { /* SYNC_READ, no response unless our ID is in the list */
        if(op==2){if(broadcast)return 0;if(n!=2)break;}
        else {
            if(n<3)return 0;
            unsigned found=0;
            for(unsigned i=2;i<n;i++)if(p[i]==s->own_id){s->slot=(uint8_t)(i-2);found++;}
            if(found!=1)return 0;
            s->scheduled_reply=true;
        }
        if(!p[1]||p[1]>LS_REPLY_DATA||(op==0x82&&!native_range(p[0],p[1])))break;
        s->read_size=p[1]; /* Keep the requested slot width even on read error. */
        int count=s->io.read?s->io.read(s->io.context,p[0],s->tx+5,p[1]):-1;
        if(count<0||(unsigned)count!=p[1])return reply(s,0,0x40);
        return reply(s,(unsigned)count,0);
    }
    case 3: /* WRITE */
        extension_reply=n&&p[0]>=LS_NATIVE_BYTES;
        if(n<2)break;
        if(broadcast&&!native_range(p[0],n-1))return 0;
        if(write(s,p[0],p+1,n-1,true))goto status;
        break;
    case 4: /* REG_WRITE: only ordinary native registers may be staged */
        if(n<2||!native_range(p[0],n-1)||!write(s,p[0],p+1,n-1,false))break;
        s->staged_address=p[0];s->staged_count=(uint8_t)(n-1);
        memcpy(s->staged,p+1,n-1);s->has_staged=true;
        if(s->io.pending)s->io.pending(s->io.context,true);
        goto status;
    case 5: /* ACTION: validate again because ownership may have changed */
        if(n)break;
        if(s->has_staged){
            s->has_staged=false;
            if(s->io.pending)s->io.pending(s->io.context,false);
            if(!write(s,s->staged_address,s->staged,s->staged_count,true))break;
        }
        goto status;
    case 0x83: { /* SYNC_WRITE: inspect the whole checksummed frame first */
        if(n<4||!native_range(p[0],p[1])||(n-2)%(p[1]+1))break;
        const uint8_t *ours=0;
        for(unsigned i=2;i<n;i+=p[1]+1)if(p[i]==s->own_id){if(ours)return 0;ours=p+i+1;}
        if(ours&&!write(s,p[0],ours,p[1],true))break;
        goto status;
    }
    case 6: case 8: case 11:
        if(broadcast||!s->io.command||(n&&(op!=11||n!=2)))break;
        if(s->io.command_valid&&!s->io.command_valid(s->io.context,op,p,n))break;
        /* Persistent configuration completes before ACK. Only reset must wait
         * for the last reply stop bit, including factory-reset completion. */
        if(op!=8 && !s->io.command(s->io.context,op,p,n))break;
        if(op==11)goto status;
        s->deferred_instruction=8;s->deferred_count=0;
        if(n)memcpy(s->deferred_data,p,n);
        goto status;
    }
    error=0x40;
status:
    if(!broadcast&&(extension_reply||s->io.reply_level(s->io.context)))return reply(s,0,error);
    return 0;
}

void lean_sts_after_tx(struct lean_sts *s)
{
    if(s->deferred_instruction){
        uint8_t op=s->deferred_instruction;s->deferred_instruction=0;
        s->io.command(s->io.context,op,s->deferred_data,s->deferred_count);
    }
}
