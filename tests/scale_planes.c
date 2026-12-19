#include "../src/xreal_scale.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
int main(void) {
    struct xreal_scale *s=NULL;
    unsigned char src[128*8+128],dst[128*8+128];
    for(unsigned i=0;i<sizeof(src);i++) src[i]=(unsigned char)(i*11+3);
    memset(dst,0xa5,sizeof(dst));
    assert(xreal_scale_plane_strided(&s,src,51,37,5,dst,57,37,5));
    for(int y=0;y<5;y++) {
        assert(!memcmp(src+y*51,dst+y*57,37));
        for(int x=37;x<57;x++) assert(dst[y*57+x]==0xa5);
    }
    assert(s==NULL); /* identity copy does not create scaler worker threads */
    memset(dst,0xa5,sizeof(dst));
    assert(xreal_scale_plane_strided(&s,src,128,128,4,dst,80,64,4));
    for(int y=0;y<4;y++) {
        for(int x=0;x<64;x++) assert(dst[y*80+x]==(unsigned)((src[y*128+2*x]+src[y*128+2*x+1]+1)/2));
        for(int x=64;x<80;x++) assert(dst[y*80+x]==0xa5);
    }
    memset(src,71,sizeof(src));
    assert(xreal_scale_plane_strided(&s,src,64,64,4,dst,96,96,8));
    for(int i=0;i<96*8;i++) assert(dst[i]==71);
    assert(!xreal_scale_plane_strided(&s,src,64,64,4,dst,32,64,4));
    assert(!xreal_scale_plane_strided(&s,NULL,64,64,4,dst,64,64,4));
    unsigned char narrow[32*2],small[16*2];
    memset(narrow,91,sizeof(narrow));
    assert(xreal_scale_plane_strided(&s,narrow,32,32,2,small,16,16,2));
    for (unsigned i=0;i<sizeof(small);i++) assert(small[i]==91);
    xreal_scale_free(s);
    puts("YUV plane identity, padded strides, downscale, upscale and invalid input PASS");
}
