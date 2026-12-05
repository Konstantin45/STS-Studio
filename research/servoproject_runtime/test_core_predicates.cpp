#include <cmath>
#include <cstdint>
#include <cstring>
#include <Eigen/Dense>

// Compare the five pre/post-compaction guards without changing their float math.
// Bits 0..4 identify frame, filter, current model, observer and native failures.
static float value(uint32_t bits)
{
    static_assert(sizeof(float)==sizeof(uint32_t),"Requires binary32 float");
    float x;std::memcpy(&x,&bits,sizeof x);return x;
}

extern "C" uint32_t compare_predicates(const uint32_t *bits,uint32_t rows)
{
    uint32_t failures=0;
    for(uint32_t i=0;i<rows;i++,bits+=5){
        float x=value(bits[0]),y=value(bits[1]),z=value(bits[2]);
        float integral=value(bits[3]),bound=value(bits[4]);
        // Profile admission rejects nonfinite velocity bounds before healthy=true.
        if(!std::isfinite(bound))return 0x80000000u;
        bool a=std::isfinite(x)&&std::isfinite(y)&&std::abs(x)<4194303.0f&&std::abs(y)<4194303.0f;
        bool b=std::abs(x)<4194303.0f&&std::abs(y)<4194303.0f;
        if(a!=b)failures|=1;
        a=!std::isfinite(x)||x<-2147483648.0f||x>=2147483648.0f;
        b=!(x>=-2147483648.0f&&x<2147483648.0f);
        if(a!=b)failures|=2;
        a=!std::isfinite(x)||std::abs(x)>=2147483648.0f;
        b=!(std::abs(x)<2147483648.0f);
        if(a!=b)failures|=4;
        Eigen::Vector3f result(x,y,z);
        a=!result.allFinite()||!std::isfinite(integral)||std::abs(result[0])>=4194303.0f||std::abs(result[2])>2000000000.0f;
        b=!(std::abs(result[0])<4194303.0f)||!std::isfinite(result[1])||!(std::abs(result[2])<=2000000000.0f)||!std::isfinite(integral);
        if(a!=b)failures|=8;
        a=!std::isfinite(x)||std::abs(x)>=4194303.0f||!std::isfinite(y)||std::abs(y)>bound;
        b=!(std::abs(x)<4194303.0f)||!(std::abs(y)<=bound);
        if(a!=b)failures|=16;
    }
    return failures;
}
