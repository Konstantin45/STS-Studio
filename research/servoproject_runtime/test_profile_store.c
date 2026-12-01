/* Host-side flash-failure model; never opens a serial port or device. */
#include "profile_store.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint8_t flash[2][SP_SLOT_BYTES],baseline[2][SP_SLOT_BYTES];
static const uint8_t uid[12]={'o','f','f','l','i','n','e',1,2,3,4,5};
static bool released=true;static int fail_after=-1;static unsigned writes;
static struct sp_profile a,b;
static struct sp_store s;
static bool erase(void *unused,unsigned slot)
{(void)unused;assert(slot<2);memset(flash[slot],255,SP_SLOT_BYTES);return true;}
static bool program(void *unused,unsigned slot,unsigned offset,const void *data,unsigned count)
{
    (void)unused;assert(slot<2 && !(offset&1) && !(count&1));assert(offset+count<=SP_SLOT_BYTES);
    const uint8_t *p=data;
    for(unsigned i=0;i<count;i+=2){
        if(fail_after==0)return false;
        if(fail_after>0)--fail_after;
        for(unsigned j=0;j<2;j++){assert((flash[slot][offset+i+j]&p[i+j])==p[i+j]);flash[slot][offset+i+j]&=p[i+j];}
        ++writes;
    }return true;
}
static bool is_released(void *unused){(void)unused;return released;}
/* Transaction tests only: production numerical validation is not supplied by
 * this fixture and must not be replaced by this sentinel. */
static bool validate(const struct sp_profile *p){return p->provenance.method_revision==0x12345678;}
static void boot(void)
{struct sp_store_io io={erase,program,is_released,validate,0};sp_store_boot(&s,flash[0],flash[1],uid,io);}
static uint32_t crc(const struct sp_profile *p){return sp_store_crc(p,sizeof *p);}
static void stage(const struct sp_profile *p,uint32_t gen,uint32_t tx)
{
    assert(sp_store_begin(&s,uid,gen,tx,crc(p))==SP_OK);
    for(unsigned off=0;off<sizeof *p;off+=SP_CHUNK_BYTES){unsigned n=sizeof *p-off;if(n>SP_CHUNK_BYTES)n=SP_CHUNK_BYTES;
        assert(sp_store_chunk(&s,tx,off,(const uint8_t *)p+off,n)==SP_OK);}
    assert(sp_store_verify(&s,tx)==SP_OK);
}
int main(void)
{
    assert(sp_store_crc("123456789",9)==0xcbf43926);
    memset(flash,255,sizeof flash);boot();assert(!sp_store_active(&s));
    for(unsigned i=0;i<sizeof a;i++)((uint8_t *)&a)[i]=(uint8_t)(i*149+13);
    for(unsigned i=0;i<sizeof b;i++)((uint8_t *)&b)[i]=(uint8_t)(i*53+11);
    a.provenance.method_revision=b.provenance.method_revision=0x12345678;
    stage(&a,0,111);assert(!sp_store_active(&s));
    assert(sp_store_preview(&s,111)==SP_OK);assert(!memcmp(sp_store_effective(&s),&a,sizeof a));
    sp_store_end_preview(&s);assert(!sp_store_effective(&s));
    assert(sp_store_commit(&s,111)==SP_OK);assert(sp_store_commit(&s,111)==SP_OK);
    boot();assert(sp_store_generation(&s)==1);assert(!memcmp(sp_store_active(&s),&a,sizeof a));
    memcpy(baseline,flash,sizeof flash);
    uint8_t readback[SP_BODY_BYTES];
    for(unsigned off=0;off<SP_BODY_BYTES;off+=SP_CHUNK_BYTES){unsigned n=SP_BODY_BYTES-off;if(n>SP_CHUNK_BYTES)n=SP_CHUNK_BYTES;
        assert(sp_store_read(&s,off,readback+off,n)==(int)n);}
    assert(!memcmp(readback,&a,sizeof a));assert(sp_store_read(&s,SP_BODY_BYTES,readback,1)==-1);

    released=false;unsigned before=writes;
    assert(sp_store_begin(&s,uid,1,222,crc(&b))==SP_NOT_RELEASED);assert(writes==before);released=true;
    uint8_t other[12]={0};assert(sp_store_begin(&s,other,1,222,crc(&b))==SP_WRONG_UID);
    assert(sp_store_begin(&s,uid,0,222,crc(&b))==SP_STALE);
    stage(&b,1,222);
    assert(sp_store_chunk(&s,222,0,(const uint8_t *)&b,64)==SP_OK);
    assert(sp_store_chunk(&s,222,0,(const uint8_t *)&a,64)==SP_BAD_CHUNK);
    assert(sp_store_begin(&s,uid,1,223,crc(&b))==SP_BUSY);
    assert(sp_store_preview(&s,222)==SP_OK);
    assert(!memcmp(sp_store_active(&s),&a,sizeof a));assert(!memcmp(sp_store_effective(&s),&b,sizeof b));
    released=false;assert(sp_store_commit(&s,222)==SP_NOT_RELEASED);released=true;
    /* Bit corruption after VERIFY must not be accepted by COMMIT's recheck. */
    flash[s.stage][SP_HEADER_BYTES]^=1;
    assert(sp_store_commit(&s,222)==SP_BAD_PROFILE);
    boot();assert(sp_store_generation(&s)==1);assert(!memcmp(sp_store_active(&s),&a,sizeof a));

    /* Power loss at every header halfword, every chunk boundary and immediately
     * before the durable marker leaves the previous complete profile usable. */
    unsigned cases=0;
    for(int cut=0;cut<16+(SP_BODY_BYTES/2)+1;cut++){
        if(cut>=16 && (cut-16)%32 && cut!=16+SP_BODY_BYTES/2)continue;
        memcpy(flash,baseline,sizeof flash);boot();fail_after=cut;
        unsigned result=sp_store_begin(&s,uid,1,222,crc(&b));
        if(result==SP_OK)for(unsigned off=0;off<sizeof b;off+=64){unsigned n=sizeof b-off;if(n>64)n=64;
            result=sp_store_chunk(&s,222,off,(const uint8_t *)&b+off,n);if(result!=SP_OK)break;}
        if(result==SP_OK){result=sp_store_verify(&s,222);if(result==SP_OK)result=sp_store_commit(&s,222);}
        assert(result==SP_FLASH_ERROR);fail_after=-1;boot();
        assert(sp_store_generation(&s)==1);assert(!memcmp(sp_store_active(&s),&a,sizeof a));++cases;
    }
    memcpy(flash,baseline,sizeof flash);boot();stage(&b,1,222);assert(sp_store_commit(&s,222)==SP_OK);
    boot();assert(sp_store_generation(&s)==2);assert(!memcmp(sp_store_active(&s),&b,sizeof b));
    assert(sp_store_rollback(&s,uid,2)==SP_OK);assert(sp_store_generation(&s)==1);
    boot();assert(sp_store_generation(&s)==1);assert(!memcmp(sp_store_active(&s),&a,sizeof a));
    printf("raw profile %u B, all %u bytes round-trip; %u interrupted transactions preserve prior profile; preview/CRC/UID/release/rollback passed\n",SP_BODY_BYTES,SP_BODY_BYTES,cases);
}
