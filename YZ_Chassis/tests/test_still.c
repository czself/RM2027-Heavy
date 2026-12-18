#include "yz_still.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do {if (!(x)) {fprintf(stderr,"%d: %s\n",__LINE__,#x);exit(1);}} while (0)
static unsigned u32(const unsigned char *p)
{
    return p[0]|(unsigned)p[1]<<8|(unsigned)p[2]<<16|(unsigned)p[3]<<24;
}
static unsigned pos(const unsigned char *p) {return (unsigned)p[1]*256+p[2];}
static unsigned speed(const unsigned char *p) {return (unsigned)p[3]*16+(p[4]>>4);}
static void constants(YzStill *s,unsigned p,unsigned v)
{
    yz_still_init(s);
    for (unsigned i=0;i<32;i++) CHECK(yz_still_push(s,p,v));
}
static void checks(void)
{
    YzStill s;
    yz_still_init(&s);
    CHECK(!yz_still_ready(&s) && !yz_still_ready(NULL));
    for (unsigned j=0;j<32;j++) {
        CHECK(yz_still_push(&s,39000,2047));
        CHECK(yz_still_ready(&s)==(j==31));
    }
    constants(&s,39000,2048);CHECK(yz_still_ready(&s));
    for (unsigned v=2031;v<=2064;v++) if (v!=2047 && v!=2048) {
        constants(&s,39000,v);CHECK(!yz_still_ready(&s));
    }
    yz_still_init(&s);
    for (unsigned j=0;j<32;j++) CHECK(yz_still_push(&s,39000,j%2 ? 2031 : 2064));
    CHECK(!yz_still_ready(&s));
    for (unsigned p=0;p<=1;p++) {
        yz_still_init(&s);
        for (unsigned j=0;j<32;j++) CHECK(yz_still_push(&s,39000+(j<16 ? p : 1-p),2047));
        CHECK(!yz_still_ready(&s));
    }
    constants(&s,39000,2047);
    CHECK(yz_still_push(&s,39001,2047));
    CHECK(yz_still_push(&s,39002,2047));
    CHECK(!yz_still_push(&s,39003,2047));
    for (unsigned j=0;j<64;j++) CHECK(!yz_still_push(&s,39003,2047));
    CHECK(!yz_still_ready(&s));
    yz_still_init(&s);CHECK(yz_still_push(&s,39000,2047));
    for (unsigned j=0;j<32;j++) CHECK(yz_still_push(&s,38999,2047));
    CHECK(yz_still_ready(&s) && s.anchor==39000);
    for (unsigned j=0;j<32;j++) CHECK(yz_still_push(&s,39002,2047));
    CHECK(yz_still_ready(&s) && s.anchor==39000 && s.anchor_high-s.anchor_low==3);
    CHECK(!yz_still_push(&s,39003,2047) && !yz_still_ready(&s));
    yz_still_init(&s);
    CHECK(!yz_still_push(&s,65536,2047));
    CHECK(!yz_still_push(&s,39000,2047) && !yz_still_ready(&s));
    constants(&s,39000,2047);CHECK(!yz_still_push(&s,39000,2030));
    constants(&s,39000,2047);CHECK(!yz_still_push(&s,39000,2065));
    constants(&s,65535,2047);CHECK(yz_still_ready(&s));
    constants(&s,0,2047);CHECK(yz_still_ready(&s));
}

/* Optional archived four-axis trace. No device or debugger is accessed.
 * Every rolling 32-row window is checked independently, then both directions
 * of an injected physical position ramp are required to fail. */
static void replay(const char *path)
{
    FILE *f=fopen(path,"rb");CHECK(f);
    unsigned char b[65544];CHECK(fread(b,1,sizeof b,f)==sizeof b && fgetc(f)==EOF);fclose(f);
    CHECK(u32(b)==4096 && !u32(b+4));
    unsigned position[1024],velocity[1024],time[1024];
    for (unsigned j=0;j<1024;j++) {
        const unsigned char *row=b+8+64*j;
        CHECK(row[8]==5);
        time[j]=u32(row+4);position[j]=pos(row+8);velocity[j]=speed(row+8);
        CHECK(!j || (time[j]>time[j-1] && time[j]-time[j-1]<=4000));
    }
    unsigned passed=0,first=0;
    for (unsigned start=0;start<=1024-32;start++) {
        YzStill s;yz_still_init(&s);
        for (unsigned j=0;j<32;j++) yz_still_push(&s,position[start+j],velocity[start+j]);
        if (yz_still_ready(&s)) {passed++;if (!first) first=start+32;}
        /* +/-0.01 rad/s, encoded using 25/65535 rad per position code.
         * Rounded deterministic drift preserves the source estimator noise. */
        for (int sign=-1;sign<=1;sign+=2) {
            yz_still_init(&s);
            for (unsigned j=0;j<32;j++) {
                const unsigned delta=(unsigned)(((uint64_t)(time[start+j]-time[start])*65535+1250000000ULL)/2500000000ULL);
                yz_still_push(&s,(unsigned)((int)position[start+j]+sign*(int)delta),velocity[start+j]);
            }
            CHECK(!yz_still_ready(&s));
        }
    }
    CHECK(passed && first);
    YzStill whole;yz_still_init(&whole);
    unsigned rejected_at=0;
    for (unsigned j=0;j<1024;j++) if (!yz_still_push(&whole,position[j],velocity[j]) && !rejected_at) rejected_at=j+1;
    printf("%s: %u/993 independent windows pass, first at sample %u; anchored rejection at %u; 1986 +/-0.01rad/s ramps rejected\n",path,passed,first,rejected_at);
}

int main(int argc,char **argv)
{
    checks();
    for (int i=1;i<argc;i++) replay(argv[i]);
    puts("stationary-window tests passed");
    return 0;
}
