/* Boundary vectors, not a motor model. Only the frame encoder is linked. */
#include "trial.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned count;
#define TEST(expr) do { ++count; if (!(expr)) { fprintf(stderr, "axis line %d %s\n",__LINE__,#expr); exit(1); } } while(0)

static void clock_sample(DmTrialInput *in, unsigned ms)
{
    in->now+=ms;
    in->rc.stamp_ms=in->now;
    for (unsigned i=0;i<4;i++) in->motor[i].stamp_ms=in->now;
}

static void one(unsigned id,int dir)
{
    DmTrial t={0};
    DmTrialLimits c={.id=id,.temp_limit=45,.timeout_raw=400,.duration_ms=35,
        .lower=-1,.upper=1,.travel=.02f,.max_speed=.5f,.trip_nm=1,.kp=40,.kd=.3f,.direction=dir};
    DmTrialInput in={.now=UINT32_MAX-10,.timeout_raw=400,.bus_ok=true,.wheels_still=true,
        .independent_stop_ok=true,.timeout_verified=true,
        .rc={.valid=true,.sb_position=YZ_DOWN,.height=YZ_DOWN}};
    for (unsigned i=0;i<4;i++) {
        in.motor_id[i]=i+5;
        in.motor[i]=(YzSample){.valid=true,.mos_temp=23,.rotor_temp=23};
    }
    clock_sample(&in,0);
    DmTrialInput b;
#define BLOCK(change) do { b=in; change; TEST(!dm_trial_begin(&t,&c,&b) && t.stage==DM_TRIAL_LOCKED); } while(0)
    BLOCK(b.motor[0].mos_temp=45);
    BLOCK(b.independent_stop_ok=false);
    BLOCK(b.timeout_raw=0);
    BLOCK(b.motor_id[3]=7);
    BLOCK(b.rc.enabled=true);
    BLOCK(b.rc.sd_transition=true);
    BLOCK(b.wheels_still=false);
    BLOCK(b.timeout_verified=false);
    BLOCK(b.motor[1].speed=.051f);
#undef BLOCK
    TEST(dm_trial_begin(&t,&c,&in));
    YzFrame f;
    in.rc.enabled=true;
    clock_sample(&in,3);
    TEST(!dm_trial_tick(&t,&in,&f) && t.stage==DM_TRIAL_WAIT_HOLD);
    DmTrial displaced=t;
    b=in;
    b.motor[id-5].position_rad=3.f*25.f/65535.f;
    b.rc.proceed=true;
    clock_sample(&b,3);
    TEST(!dm_trial_tick(&displaced,&b,&f) && !f.dlc &&
         displaced.stage==DM_TRIAL_DONE && displaced.end==DM_END_FEEDBACK);
    in.rc.sd_transition=true;
    clock_sample(&in,3);
    TEST(!dm_trial_tick(&t,&in,&f) && t.stage==DM_TRIAL_WAIT_HOLD && !f.dlc);
    in.rc.sd_transition=false;
    in.rc.proceed=true;
    clock_sample(&in,3);
    TEST(dm_trial_tick(&t,&in,&f) && t.stage==DM_TRIAL_STARTING);
    TEST(f.bus==1 && f.id==id && f.dlc==8 && f.data[7]==0xfc);
    YzFrame invalid=f;
    invalid.id=id==8 ? 7 : id+1;
    TEST(!dm_trial_enable_sent(&t,&invalid,in.now));
    TEST(!dm_trial_enable_sent(&t,&f,in.now+4));
    TEST(dm_trial_enable_sent(&t,&f,in.now) && !dm_trial_enable_sent(&t,&f,in.now));
    in.motor[id-5].dm_status=1;
    DmTrial old=t;
    TEST(dm_trial_tick(&old,&in,&f) && f.data[7]==0xfd && old.end==DM_END_FEEDBACK);
    clock_sample(&in,3);
    TEST(dm_trial_tick(&t,&in,&f) && t.stage==DM_TRIAL_MOVING && f.id==id);
    int pos=f.data[0]*256+f.data[1];
    TEST((pos*2-65535)*dir>0);
    if (id>=7) {
        DmTrial a=t;
        b=in;
        /* The unselected leg is disabled. Slow drift cannot be hidden by zero reported speed. */
        b.motor[id==7 ? 3 : 2].position_rad=3.f*25.f/65535.f;
        clock_sample(&b,3);
        TEST(dm_trial_tick(&a,&b,&f) && a.end==DM_END_FEEDBACK && f.id==id && f.data[7]==0xfd);
        a=t;
        b=in;
        for (int step=6;step>=4;step--) {
            clock_sample(&b,3);
            b.motor[id-5].position_rad=(32768+dir*step)*25.f/65535.f-12.5f;
            TEST(dm_trial_tick(&a,&b,&f) && f.id==id);
            if (step>4) TEST(a.stage==DM_TRIAL_MOVING);
            else TEST(a.stage==DM_TRIAL_STOPPING && a.end==DM_END_DIRECTION && f.data[7]==0xfd);
        }
    }
    if (id<7) {
        DmTrial paced=t;
        b=in;
        /* 同一位置反复更新。位置给定在 0.5/40 rad 停住，恢复时只走一拍。 */
        for (unsigned k=0;k<9;k++) {
            clock_sample(&b,3);
            TEST(dm_trial_tick(&paced,&b,&f) && paced.stage==DM_TRIAL_MOVING);
            TEST(paced.track_step<=.012501f);
        }
        TEST(fabsf(paced.track_step-.0125f)<1e-6f);
        DmTrial timed=paced;
        DmTrialInput late=b;
        late.motor[id-5].position_rad=dir*.002f;
        clock_sample(&late,3);
        TEST(dm_trial_tick(&timed,&late,&f) && timed.track_step>.0125f &&
             timed.track_step<=.014001f);
        clock_sample(&late,3);
        TEST(dm_trial_tick(&timed,&late,&f) && timed.end==DM_END_TIME && f.data[7]==0xfd);
        b.rc.enabled=false;
        clock_sample(&b,3);
        TEST(dm_trial_tick(&paced,&b,&f) && paced.end==DM_END_SA && f.data[7]==0xfd);
    }
    clock_sample(&in,3);
#define OFF(change,why) do { old=t; b=in; change; TEST(dm_trial_tick(&old,&b,&f)); \
        TEST(old.stage==DM_TRIAL_STOPPING && old.end==why && f.id==id && f.data[7]==0xfd); } while (0)
    OFF(b.rc.enabled=false,DM_END_SA);
    OFF(b.rc.proceed=false,DM_END_HOLD);
    OFF(b.rc.sd_transition=true,DM_END_HOLD);
    OFF(b.rc.lost++,DM_END_INPUT);
    OFF(b.motor[id-5].position_rad=-.003f*dir,DM_END_DIRECTION);
    OFF(b.motor[id-5].position_rad=.021f*dir,DM_END_TRAVEL);
    OFF(b.motor[id-5].torque_nm=1,DM_END_FEEDBACK);
    OFF(b.motor[id-5].rotor_temp=46,DM_END_FEEDBACK);
    OFF(b.motor_id[id-5]=0,DM_END_FEEDBACK);
    OFF(b.bus_ok=false,DM_END_BUS);
    OFF(old.start-=35,DM_END_TIME);
#undef OFF
    TEST(!dm_trial_stop_sent(&old,&invalid,in.now));
    TEST(dm_trial_stop_sent(&old,&f,in.now));
    in.motor[id-5].dm_status=0;
    TEST(!dm_trial_check_stop(&old,&in) && !old.disabled_confirmed);
    clock_sample(&in,3);
    b=in; b.motor_id[id-5]=0;
    TEST(!dm_trial_check_stop(&old,&b));
    /* 从中间码到两边各一步，逐帧都很慢，但整个窗口已跨两码。 */
    DmTrial drift=old;
    b=in;
    for (unsigned k=0;k<16;k++) {
        unsigned code=k==15 ? 35254 : k==1 ? 35252 : 35253;
        b.motor[id-5].position_rad=25.f*code/65535.f-12.5f;
        TEST(!dm_trial_check_stop(&drift,&b));
        clock_sample(&b,3);
    }
    TEST(drift.still_samples==0 && drift.disabled_confirmed && !drift.still_confirmed);
    for (unsigned k=1;k<=16;k++) {
        in.motor[id-5].position_rad=25.f*(35253+(k%2))/65535.f-12.5f;
        TEST(dm_trial_check_stop(&old,&in)==(k==16));
        TEST(old.disabled_confirmed && old.still_samples==k);
        if (k!=16) TEST(!dm_trial_check_stop(&old,&in));
        clock_sample(&in,3);
    }
}
/* 12-18 14:51 观测档的位置码。只把实测起点送入编码和停机测试，
 * 此处的保护边界是固定测试输入，不写入实车标定。 */
static void supported_legs(void)
{
    const unsigned support[]={35263,28736},ground[]={33968,30141};
    for (unsigned side=0;side<2;side++) for (unsigned down=0;down<2;down++) {
        const unsigned id=7+side;
        const int up=ground[side]<support[side] ? -1 : 1;
        const int direction=down ? -up : up;
        DmTrialInput in={.now=30,.timeout_raw=400,.bus_ok=true,.wheels_still=true,
            .independent_stop_ok=true,.timeout_verified=true,
            .rc={.valid=true,.sb_position=YZ_DOWN,.height=YZ_DOWN}};
        for (unsigned i=0;i<4;i++) {
            in.motor_id[i]=5+i;
            in.motor[i]=(YzSample){.valid=true,.mos_temp=23,.rotor_temp=23};
            if (i>=2) in.motor[i].position_rad=support[i-2]*25.f/65535.f-12.5f;
        }
        float start=in.motor[id-5].position_rad;
        DmTrialLimits c={.id=id,.direction=direction,.temp_limit=45,.timeout_raw=400,
            .duration_ms=35,.lower=start-.05f,.upper=start+.05f,.travel=.02f,
            .max_speed=.5f,.trip_nm=1,.kp=40,.kd=.3f};
        DmTrial t={0};
        YzFrame f;
        clock_sample(&in,0);
        TEST(dm_trial_begin(&t,&c,&in));
        in.rc.enabled=true;
        clock_sample(&in,3);
        TEST(!dm_trial_tick(&t,&in,&f) && t.stage==DM_TRIAL_WAIT_HOLD);
        in.rc.proceed=true;
        clock_sample(&in,3);
        TEST(dm_trial_tick(&t,&in,&f) && f.id==id && f.data[7]==0xfc);
        TEST(dm_trial_enable_sent(&t,&f,in.now));
        in.motor[id-5].dm_status=1;
        clock_sample(&in,3);
        TEST(dm_trial_tick(&t,&in,&f) && f.id==id && t.stage==DM_TRIAL_MOVING);
        int target=(int)f.data[0]*256+f.data[1];
        TEST((target-(int)support[side])*direction>0);
        in.rc.proceed=false;
        clock_sample(&in,3);
        TEST(dm_trial_tick(&t,&in,&f) && t.end==DM_END_HOLD && f.id==id && f.data[7]==0xfd);
    }
}

int main(void)
{
    YzDmWindow w={0};
    for (unsigned i=0;i<=65535;i++) {
        TEST(yz_dm_quiet_position(&w,25.f*i/65535.f-12.5f,true) && w.low==i && w.high==i);
        TEST(yz_dm_quiet_position(&w,((2.f*i-65535.f)/65535.f)*12.5f,true) && w.low==i && w.high==i);
    }
    TEST(!yz_dm_quiet_position(&w,NAN,true));
    TEST(!yz_dm_quiet_position(&w,12.6f,true));
    for (unsigned i=5;i<=8;i++) { one(i,1); one(i,-1); }
    supported_legs();
    printf("axis checks %u, no external I/O\n",count);
}
