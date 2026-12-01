/* One-slot Flash failure model, no serial/device. Profile sentinel validates
 * transaction behavior only, NOT the still-required production math checks. */
#include "profile_store.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static union { uint32_t align;uint8_t bytes[SP_SLOT_BYTES]; } memory,baseline;
#define flash memory.bytes
static const uint8_t uid[12]={'o','f','f','l','i','n','e',1,2,3,4,5};
static struct sp_store s;
static struct sp_profile a,b;
static bool released=true,locked,inhibited=true,lose_quiescence,marker_ack_lost;
static const struct sp_profile *view;
static int cut=-1;
static unsigned actions,erases,finishes;
static bool step(void){if(cut==0)return false;if(cut>0)--cut;++actions;return true;}
static bool enter(void *p){(void)p;if(!released)return false;locked=true;inhibited=true;view=0;return true;}
static bool quiet(void *p){(void)p;return released&&locked&&!view;}
static bool erase(void *p)
{
    (void)p;assert(quiet(0)&&!sp_store_active(&s));++erases;
    /* Model erase interruption within each physical 1 KiB page. */
    for(unsigned i=0;i<SP_SLOT_BYTES;i+=2){if(!step())return false;flash[i]=flash[i+1]=255;}
    return true;
}
static bool program(void *p,unsigned offset,const void *data,unsigned count)
{
    (void)p;assert(quiet(0)&&!sp_store_active(&s));assert(!(offset&1)&&!(count&1)&&offset+count<=SP_SLOT_BYTES);
    const uint8_t *bytes=data;
    for(unsigned i=0;i<count;i+=2){
        if(!step())return false;
        for(unsigned j=0;j<2;j++){assert((flash[offset+i+j]&bytes[i+j])==bytes[i+j]);flash[offset+i+j]&=bytes[i+j];}
    }
    if(lose_quiescence){released=false;lose_quiescence=false;}
    return !(marker_ack_lost&&offset==0&&count==2&&bytes[0]==0x3c);
}
static bool validate(const struct sp_profile *p){return p->provenance.method_revision==0x12345678;}
static void done(void *p,const struct sp_profile *profile)
{
    (void)p;++finishes;view=profile;inhibited=!profile;locked=false;
    /* A valid record permits a future explicit control command, never torque. */
}
static void boot(void)
{
    released=true;locked=false;view=0;inhibited=true;cut=-1;
    struct sp_store_io io={enter,quiet,erase,program,done,validate,0};
    sp_store_boot(&s,flash,uid,io);
}
static struct sp_store_request request(const struct sp_profile *p,uint32_t generation,uint32_t tx)
{
    struct sp_store_request r={0};memcpy(r.uid,uid,12);r.archive_receipt[0]=42;
    r.prior_valid=s.valid;r.prior_generation=sp_store_generation(&s);
    r.prior_record_crc=sp_store_crc(flash,sizeof flash);r.generation=generation;r.transaction=tx;
    r.body_crc=sp_store_crc(p,sizeof *p);return r;
}
static unsigned write_body(const struct sp_profile *p,uint32_t tx)
{
    for(unsigned off=0;off<SP_BODY_BYTES;off+=64){unsigned n=SP_BODY_BYTES-off;if(n>64)n=64;
        unsigned result=sp_store_chunk(&s,tx,off,(const uint8_t *)p+off,n);if(result)return result;}
    return sp_store_verify(&s,tx);
}
static unsigned replace(const struct sp_profile *p,uint32_t gen,uint32_t tx)
{
    struct sp_store_request r=request(p,gen,tx);unsigned result=sp_store_begin(&s,&r);
    if(!result)result=write_body(p,tx);
    if(!result)result=sp_store_commit(&s,tx);
    return result;
}
int main(void)
{
    assert(sp_store_crc("123456789",9)==0xcbf43926);
    memset(flash,255,sizeof flash);boot();assert(!view&&inhibited&&!sp_store_generation(&s));
    for(unsigned i=0;i<sizeof a;i++){((uint8_t *)&a)[i]=(uint8_t)(i*149+13);((uint8_t *)&b)[i]=(uint8_t)(i*53+11);}
    a.provenance.method_revision=b.provenance.method_revision=0x12345678;
    assert(replace(&a,7,111)==SP_OK);assert(view&&!inhibited);assert(sp_store_generation(&s)==7);
    assert(sp_store_commit(&s,111)==SP_OK);boot();assert(!memcmp(view,&a,sizeof a));baseline=memory;
    uint8_t all[SP_SLOT_BYTES];assert(sp_store_read(&s,0,all,sizeof all)==sizeof all);
    assert(!memcmp(all,flash,sizeof all));assert(sp_store_read(&s,5120,all,1)==-1);

    struct sp_store_request r=request(&b,8,222),bad=r;unsigned before=actions;
    released=false;assert(sp_store_begin(&s,&r)==SP_NOT_RELEASED);released=true;
    bad.uid[0]^=1;assert(sp_store_begin(&s,&bad)==SP_WRONG_UID);bad=r;
    bad.prior_record_crc^=1;assert(sp_store_begin(&s,&bad)==SP_STALE);bad=r;
    bad.prior_generation--;assert(sp_store_begin(&s,&bad)==SP_STALE);bad=r;
    bad.generation=9;assert(sp_store_begin(&s,&bad)==SP_STALE);bad=r;
    memset(bad.archive_receipt,0,16);assert(sp_store_begin(&s,&bad)==SP_BAD_COMMAND);
    assert(actions==before&&view);assert(sp_store_begin(&s,&r)==SP_OK);assert(!view&&locked&&inhibited);
    unsigned prior_erases=erases;assert(sp_store_begin(&s,&r)==SP_OK&&erases==prior_erases);
    bad=r;bad.archive_receipt[1]=1;assert(sp_store_begin(&s,&bad)==SP_BUSY);
    assert(sp_store_chunk(&s,222,0,(const uint8_t *)&b,64)==SP_OK);
    assert(sp_store_chunk(&s,222,0,(const uint8_t *)&b,64)==SP_OK);
    assert(sp_store_chunk(&s,222,0,(const uint8_t *)&a,64)==SP_BAD_CHUNK);
    assert(sp_store_chunk(&s,222,128,(const uint8_t *)&b,64)==SP_BAD_CHUNK);
    struct sp_store_status status;sp_store_status(&s,&status);
    assert(!status.valid&&status.updating&&status.received==64&&status.stage_generation==8&&status.generation==0);
    assert(sp_store_abort(&s,223)==SP_STALE);assert(sp_store_abort(&s,222)==SP_OK);assert(!view&&inhibited);
    boot();assert(!s.valid&&!view&&inhibited);
    /* Recovery explicitly supplies generation91, never inferred from debris. */
    r=request(&a,91,333);bad=r;bad.prior_generation=7;
    assert(sp_store_begin(&s,&bad)==SP_BAD_COMMAND);assert(replace(&a,91,333)==SP_OK);

    /* VERIFY is not permission to accept subsequently corrupted coefficients. */
    memory=baseline;boot();r=request(&b,8,222);assert(sp_store_begin(&s,&r)==SP_OK);assert(write_body(&b,222)==SP_OK);
    flash[64]^=1;assert(sp_store_commit(&s,222)==SP_BAD_PROFILE);boot();assert(!s.valid&&!view);
    /* Loss of exclusion after invalidation prevents erase and any publication. */
    memory=baseline;boot();r=request(&b,8,222);prior_erases=erases;lose_quiescence=true;
    assert(sp_store_begin(&s,&r)==SP_FLASH_ERROR&&erases==prior_erases&&!view&&inhibited);

    /* Every mutation cut: old marker, entire partial erase, header, every body
     * halfword and final marker. Boot exposes only intact old (cut0) or NULL. */
    unsigned cases=0,total=1+SP_SLOT_BYTES/2+31+SP_BODY_BYTES/2+1;
    for(unsigned at=0;at<total;at++){
        memory=baseline;boot();cut=(int)at;
        unsigned result=replace(&b,8,222);assert(result==SP_FLASH_ERROR);boot();
        if(at==0){assert(s.valid&&!memcmp(view,&a,sizeof a));}
        else {assert(!s.valid&&!view&&inhibited&&sp_store_generation(&s)==0);}
        ++cases;
    }
    memory=baseline;boot();marker_ack_lost=true;assert(replace(&b,8,222)==SP_OK);marker_ack_lost=false;
    boot();assert(s.valid&&!memcmp(view,&b,sizeof b));assert(sp_store_generation(&s)==8);
    /* Invalid UID, tail or complete-but-uncommitted record never becomes active. */
    flash[5119]=0;boot();assert(!s.valid&&!view&&inhibited);
    printf("single-slot SPC1: %u interrupted halfword/erase cuts; archive identity, exclusion, duplicates, full read, recovery and marker-last passed\n",cases);
    return 0;
}
