#include "yz_still.h"
#include <string.h>

void yz_still_init(YzStill *s)
{
    if (s) memset(s,0,sizeof *s);
}

bool yz_still_push(YzStill *s,unsigned position,unsigned speed)
{
    if (!s) return false;
    if (position>65535 || speed<YZ_STILL_SPEED_MIN || speed>YZ_STILL_SPEED_MAX) {
        s->rejected=true;
        return false;
    }
    if (!s->count) s->anchor=s->anchor_low=s->anchor_high=(uint16_t)position;
    if (position<s->anchor_low) s->anchor_low=(uint16_t)position;
    if (position>s->anchor_high) s->anchor_high=(uint16_t)position;
    if (position+2u<s->anchor || position>(unsigned)s->anchor+2u) s->rejected=true;
    s->position[s->next]=(uint16_t)position;
    s->speed[s->next]=(uint16_t)speed;
    s->next=(uint8_t)((s->next+1u)%YZ_STILL_SAMPLES);
    if (s->count<YZ_STILL_SAMPLES) s->count++;
    return !s->rejected;
}

bool yz_still_ready(const YzStill *s)
{
    if (!s || s->rejected || s->count!=YZ_STILL_SAMPLES) return false;
    unsigned histogram[YZ_STILL_SPEED_MAX-YZ_STILL_SPEED_MIN+1]={0};
    uint64_t sum=0,square=0;
    uint32_t first=0,second=0;
    unsigned low=65535,high=0;
    for (unsigned j=0;j<YZ_STILL_SAMPLES;j++) {
        const unsigned i=(s->next+j)%YZ_STILL_SAMPLES;
        const unsigned p=s->position[i],v=s->speed[i];
        if (v<YZ_STILL_SPEED_MIN || v>YZ_STILL_SPEED_MAX) return false;
        histogram[v-YZ_STILL_SPEED_MIN]++;
        sum+=v;square+=(uint64_t)v*v;
        if (j<16) first+=p;else second+=p;
        if (p<low) low=p;
        if (p>high) high=p;
    }
    const int net=(int)s->position[(s->next+31u)%YZ_STILL_SAMPLES]-(int)s->position[s->next];
    const int half=(int)second-(int)first;
    if (high-low>2 || net<-1 || net>1 || half<-4 || half>4 ||
        32u*square-sum*sum>25u*32u*32u) return false;
    unsigned cumulative=0,median_low=0,median_high=0;
    for (unsigned i=0;i<sizeof histogram/sizeof *histogram;i++) {
        const unsigned before=cumulative;
        cumulative+=histogram[i];
        if (before<16 && cumulative>=16) median_low=i+YZ_STILL_SPEED_MIN;
        if (before<17 && cumulative>=17) {median_high=i+YZ_STILL_SPEED_MIN;break;}
    }
    return median_low+median_high>=4094 && median_low+median_high<=4096;
}
