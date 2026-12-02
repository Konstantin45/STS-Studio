#include <stddef.h>

/* Build separately without builtins/LTO so these loops cannot call themselves. */
void *memcpy(void *destination,const void *source,size_t count)
{
    unsigned char *out=destination;
    const unsigned char *in=source;
    while(count--)*out++=*in++;
    return destination;
}

void *memset(void *destination,int value,size_t count)
{
    unsigned char *out=destination;
    while(count--)*out++=(unsigned char)value;
    return destination;
}

int memcmp(const void *first,const void *second,size_t count)
{
    const unsigned char *a=first,*b=second;
    while(count--){
        int difference=(int)*a++-(int)*b++;
        if(difference)return difference;
    }
    return 0;
}
