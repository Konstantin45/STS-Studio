#include "protocol_mode.h"
#include <string.h>

static uint32_t get32(const uint8_t *p)
{ return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24; }
static void put32(uint8_t *p,uint32_t n)
{ for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(n>>(8*i)); }
static bool available(const struct protocol_mode *s)
{
    uint8_t id=s->io.id(s->io.context);
    return id>=1 && id<=253 && s->io.quiescent(s->io.context);
}
static void response(const struct protocol_mode *s,uint8_t result,uint32_t echo,uint8_t out[32])
{
    memset(out,0,32);memcpy(out,"WM\1",3);out[3]=result;out[4]=s->mode;out[5]=s->pending;
    out[6]=(s->pending==PM_NONE&&available(s)?PM_CAN_SWITCH:0)|(s->pending!=PM_NONE?PM_PENDING:0)|(s->committed?PM_COMMITTED:0);
    memcpy(out+8,s->uid,12);put32(out+20,echo);put32(out+24,s->last_nonce);
    put32(out+28,s->io.generation(s->io.context));
}
void protocol_mode_init(struct protocol_mode *s,const uint8_t uid[12],struct protocol_mode_io io)
{
    memset(s,0,sizeof(*s));s->io=io;memcpy(s->uid,uid,12);s->pending=PM_NONE;
    /* Every reset boots STS; controller/bridge release is board startup duty. */
}
bool protocol_mode_read(const struct protocol_mode *s,uint8_t out[32])
{
    if(s->mode!=PM_STS)return false;
    response(s,s->last_result,0,out);return true;
}
int protocol_mode_command(struct protocol_mode *s,uint8_t wire,uint8_t node,
                          const uint8_t *body,unsigned size,uint8_t out[32])
{
    uint8_t result=PM_PACKET;uint32_t nonce=0;
    if(wire!=s->mode || node!=s->io.id(s->io.context) || node<1 || node>253)return -1;
    /* Even a rejected, addressed extension must have an old-wire ACK so
     * reply-level0 cannot turn a valid pending switch into a silent switch. */
    s->ack_required=true;
    if(size!=20 || !body || body[0]!=PM_ESCAPE || body[1]!=1 || body[2]>1 || body[3]>1)goto done;
    nonce=get32(body+16);
    if(memcmp(body+4,s->uid,12)){result=PM_UID;goto done;}
    if(!nonce){result=PM_NONCE;goto done;}
    if(body[2]==0){result=PM_OK;goto done;} /* genuinely read-only query */
    if(nonce==s->last_nonce){
        result=body[3]==s->last_target ? s->last_result : PM_NONCE;
        goto done;
    }
    if(s->pending!=PM_NONE || !available(s)){result=PM_BUSY;goto done;}
    s->last_nonce=nonce;s->last_target=body[3];s->last_result=PM_OK;
    s->committed=false;
    /* A same-mode transaction is still idempotent, but never resets parsers. */
    if(body[3]==s->mode)s->committed=true;else s->pending=body[3];
    result=PM_OK;
done:
    response(s,result,nonce,out);return result;
}
void protocol_mode_after_tx(struct protocol_mode *s)
{
    uint8_t target=s->pending;s->ack_required=false;
    if(target==PM_NONE)return;
    s->pending=PM_NONE;
    if(!available(s)){s->last_result=PM_BUSY;return;}
    s->io.transition(s->io.context,target);
    s->mode=target;s->committed=true;
}
