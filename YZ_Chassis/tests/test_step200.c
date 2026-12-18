/* Fixed boundary inputs only. No dynamics and no physical I/O. These values
 * deliberately exercise logic branches. Never use them as board settings. */
#include "board/drive/yz_link.h"
#include "board/drive/yz_record.h"
#include "board/drive/yz_settings.h"
#include "motion/yz_keyboard.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr,"step200:%d %s\n",__LINE__,#x); exit(1); } } while (0)
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *bus, CAN_TxHeaderTypeDef *h,
                                      const uint8_t *d, uint32_t *mailbox)
{
    (void)bus; (void)h; (void)d; (void)mailbox;
    abort(); /* A call to real transmission code always fails this test. */
}
static CAN_HandleTypeDef can1={1},can2={2};

typedef struct {
    YzMotion m;
    YzDevices dev;
    YzFeedback fb;
    YzRadio r;
} Case;

/* Only follow the main fixture. Fault-injection branches copy the same
 * Case by value and must not add frames/events to its successful path. */
static bool tracing;
static const Case *trace_source;

static void trace_inputs(const Case *x)
{
    if (x->fb.receipt.kind==YZ_BATCH_NONE || x->fb.receipt.kind==YZ_BATCH_REG) return;
    for (unsigned i=0;i<2;++i) {
        const YzSample *s=&x->fb.leg[i];
        const unsigned p=lroundf((s->position_rad+12.5f)*65535.f/25.f);
        const unsigned v=lroundf((s->speed+10.f)*4095.f/20.f);
        const unsigned t=lroundf((s->torque_nm+28.f)*4095.f/56.f);
        CHECK(p<=65535 && v<=4095 && t<=4095);
        YzFrame f={.bus=1,.dlc=8,.data={7+i+16*s->dm_status,p>>8,p&255,v>>4,
            ((v&15)<<4)|(t>>8),t&255,s->mos_temp,s->rotor_temp}};
        yz_record_leg(&f,(x->m.last_ms*1000+1100+800*i)*YZ_CLOCK_MHZ);
    }
}

static Case start(YzFieldMode mode)
{
    YzConfig c;
    YzTuning t;
    Case x={0};
    CHECK(yz_drive_profile(&c,&t));
    c.groups=yz_pair(mode) ? YZ_WHEELS|YZ_LEGS : YZ_ALL;
    c.dm=(YzDmControl){.track_mode=DM_MODE_MIT,.leg_mode=DM_MODE_MIT,
        .leg_kp=100,.leg_kd=3,.track_kd=1,.serial_master_zero=true};
    c.max_track_radps=8;
    c.leg_rate_radps=.6f;
    for (unsigned i=0;i<2;i++) {
        c.track[i].motor.sign=i ? -1 : 1;
        c.leg[i].min_rad=-1.83f;
        c.leg[i].max_rad=-.70f;
        c.loops.leg_kp[i]=20;
        c.loops.track_wrap_rad[i]=25;
        c.loops.track[i]=(YzPhaseTune){8,.25f};
    }
    c.field=(YzFieldLimits){.mode=mode,.independent_cutoff=true,.catch_checked=true,
        .single_axes_checked=true,.sync_checked=true,.load_checked=true,.support_checked=true,
        .watchdog={400,400,400,400},.watchdog_min_ms={18,18,18,18},
        .watchdog_test_ms={24,24,24,24},.max_watchdog_ms=30,
        .rotor_trip_rpm=600,.current_trip=1200,.wheel_temp=60,.dm_temp={60,60,60,60},
        .torque_trip_nm={4,4,5,5},.speed_trip_radps={10,10,1,1},
        .clearance_rad=.012f,.pair_travel_rad=.05f,.hold_drift_rad=.004f,
        .load_min_nm={.15f,.15f},.unload_max_nm={.06f,.06f},.release_span_rad={.012f,.012f},
        .hold_ms=100,.phase_ms=6000,.total_ms=45000,.max_lateral_m=.02f,.max_yaw_rad=.06f};
    if (mode==YZ_PAIR_UP_FIRST) {
        c.field.pair_travel_rad=.030f;
        c.field.return_margin_rad=.015f;
    }
    t.wheel_power=(YzPowerModel){50,2,.1f,.01f};
    t.home_rad=-.75f;
    t.leg_lag_rad=.008f;
    t.track_lag_radps=1.5f;
    t.lag_ms=100;
    t.contact_nm=1;
    t.release_nm=.4f;
    t.skew_rad=.04f;
    t.transfer_m=.18f;
    t.crawl_mps=.08f;
    t.crawl_accel_mps2=.3f;
    t.pulley_radps=3;
    CHECK(yz_motion_init(&x.m,&c,&t));
    CHECK(yz_bind(&x.dev,&x.m.core.cfg,&can1,&can2));
    x.r=(YzRadio){.valid=true,.keyboard=true,.mode=yz_pair(mode) ? YZ_MIDDLE : YZ_UP,
        .height=yz_pair(mode) ? YZ_DOWN : YZ_UP};
    return x;
}

static YzStage tick(Case *x)
{
    const uint32_t t=x->m.last_ms+4;
    for (int i=0;i<4;i++) {
        x->fb.encoder[i].valid=true;
        x->fb.wheel[i].valid=true;
        x->fb.wheel[i].stamp_ms=t;
    }
    x->r.stamp_ms=t;
    if (trace_source==x) trace_inputs(x);
    YzStage stage=yz_motion_tick(&x->m,t,&x->r,&x->fb);
    if (trace_source==x) yz_record_tick(&x->m,&x->fb,t*1000*YZ_CLOCK_MHZ,2200);
    return stage;
}

static uint32_t reg_value(unsigned id, unsigned rid)
{
    switch (rid) {
    case 8:return id;
    case 7:return 0;
    case 10:return 1;
    case 14:return 0x30323037u;
    case 9:return 400;
    case 21:return 0x41480000u;
    case 22:return id<7 ? 0x41f00000u : 0x41200000u;
    case 23:return id<7 ? 0x41200000u : 0x41e00000u;
    default:abort();
    }
}

static YzFrame reply(const YzFrame *req, bool active)
{
    YzFrame f={.bus=1,.dlc=8};
    const unsigned id=req->id==0x7ff ? req->data[0] : req->id;
    if (req->dlc==4) {
        memcpy(f.data,req->data,4);
        uint32_t word=reg_value(id,f.data[3]);
        memcpy(f.data+4,&word,4);
    } else {
        const unsigned p=id==7 ? 34734 : id==8 ? 30801 : 32768;
        f=(YzFrame){.bus=1,.dlc=8,.data={id+16u*active,p>>8,p&255,128,8,0,23,25}};
    }
    return f;
}

static YzPreview plan(const Case *x)
{
    YzPreview p;
    CHECK(yz_motion_frames(&p,&x->dev,&x->m));
    return p;
}

static void batch(Case *x,YzBatch expected)
{
    const bool pair=yz_pair(x->m.core.cfg.field.mode);
    const bool active=expected==YZ_BATCH_ENABLE || expected==YZ_BATCH_ON_POLL ||
                      expected==YZ_BATCH_CONTROL;
    const uint32_t now=x->m.last_ms;
    YzPreview p=plan(x);
    YzFieldLink l={0};
    uint32_t us=UINT32_MAX-500*YZ_CLOCK_MHZ;
    CHECK(yz_field_batch(&x->m)==expected);
    CHECK(yz_link_begin(&l,&x->m,&x->fb,&p,us));
    CHECK(!yz_link_begin(&l,&x->m,&x->fb,&p,us));
    x->fb.receipt=(YzReceipt){0};
    for (unsigned j=0;j<p.count;j++) {
        const YzFrame *req=yz_link_submit(&l,us);
        CHECK(req && !yz_link_submit(&l,us) && !yz_link_tx_ok(&l,us));
        CHECK(!yz_link_tx_ok(&l,us-1));
        CHECK(yz_link_tx_ok(&l,us+140*YZ_CLOCK_MHZ));
        if (req->id!=0x200) {
            const unsigned id=req->id==0x7ff ? req->data[0] : req->id;
            if (pair && id<7) CHECK(req->id==0x7ff);
            YzFrame f=reply(req,active && (!pair || id>=7));
            if (id>=7 && x->m.core.cfg.field.mode==YZ_PAIR_UP_FIRST &&
                (expected==YZ_BATCH_DISABLE || expected==YZ_BATCH_STOP_POLL)) {
                /* Keep the last actual sample through shutdown, not the initial pose. */
                unsigned p=lroundf((x->fb.leg[id-7].position_rad+12.5f)*65535.f/25.f);
                f.data[1]=p>>8;
                f.data[2]=p&255;
            }
            CHECK(yz_link_reply(&l,&x->m.core,&x->fb,&f,now,us+350*YZ_CLOCK_MHZ)==YZ_OK);
        } else CHECK(!pair);
        us+=450*YZ_CLOCK_MHZ;
        if (j+1<p.count) CHECK(!x->fb.receipt.mask && l.phase==YZ_LINK_NEXT);
    }
    CHECK(l.phase==YZ_LINK_IDLE && l.longest_us>0 && l.longest_us<4000);
    CHECK(x->fb.receipt.stamp_ms==now && x->fb.receipt.kind==expected);
    CHECK(x->fb.receipt.mask==(pair && expected==YZ_BATCH_DISABLE ? 12 : 15));
}

static Case running(YzFieldMode mode)
{
    Case x=start(mode);
    if (tracing) trace_source=&x;
    CHECK(tick(&x)==YZ_READY && !plan(&x).count);
    x.r.enabled=true;
    CHECK(tick(&x)==YZ_PREFLIGHT);
    for (int i=0;i<24;++i) {
        CHECK(!x.m.field.engaged);
        batch(&x,i<8 ? YZ_BATCH_REG : YZ_BATCH_OFF_POLL);
        if (i==0 && yz_pair(mode)) {
            Case rolled=x;
            rolled.fb.encoder[2].counts+=4000;
            CHECK(tick(&rolled)==YZ_FAULT && rolled.m.reason==YZ_TRAVEL);
            CHECK(!rolled.m.field.engaged && !plan(&rolled).count);
        }
        if (i==23) {
            Case moved=x;
            moved.fb.track[0].position_rad+=2*25.f/65535;
            CHECK(tick(&moved)==YZ_FAULT && moved.m.reason==YZ_POSE && !moved.m.field.engaged);
            CHECK(moved.m.lagged_dm==5);
            moved=x;
            moved.fb.leg[1].position_rad-=2*25.f/65535;
            CHECK(tick(&moved)==YZ_FAULT && moved.m.reason==YZ_POSE && !moved.m.field.engaged);
            CHECK(moved.m.lagged_dm==8);
        }
        CHECK(tick(&x)==(i==23 ? YZ_STARTING : YZ_PREFLIGHT));
    }
    CHECK(x.m.field.engaged && !x.m.core.out.active);
    batch(&x,YZ_BATCH_ENABLE);
    CHECK(tick(&x)==YZ_REFRESH && !x.m.core.out.active);
    batch(&x,YZ_BATCH_ON_POLL);
    CHECK(tick(&x)==(yz_pair(mode) ? YZ_PAIR_WAIT : YZ_WAIT));
    CHECK(x.m.core.out.active==(yz_pair(mode) ? YZ_LEGS : YZ_ALL));
    batch(&x,YZ_BATCH_CONTROL);
    trace_source=NULL;
    return x;
}

/* Flat driving cannot arm the field or leg-test firmware. Check the wire
 * plan too, including a stale Space+W frame during a selector change. */
static void flat_lockout(YzFieldMode mode)
{
    for (unsigned moving=0;moving<2;moving++) {
        Case x=start(mode);
        x.r.mode=YZ_DOWN;
        x.r.height=YZ_DOWN;
        CHECK(tick(&x)==YZ_READY && !plan(&x).count);
        x.r.enabled=true;
        x.r.proceed=moving;
        x.r.forward=moving ? 1.f : 0.f;
        CHECK(tick(&x)==YZ_FAULT && x.m.reason==YZ_INTERLOCK);
        CHECK(!x.m.field.engaged && !x.m.core.out.active && !plan(&x).count);
        x.r.mode=yz_pair(mode) ? YZ_MIDDLE : YZ_UP;
        x.r.height=yz_pair(mode) ? YZ_DOWN : YZ_UP;
        x.r.forward=0;
        x.r.proceed=false;
        CHECK(tick(&x)==YZ_FAULT && !plan(&x).count);
    }
    Case y=running(mode);
    y.r.mode=YZ_DOWN;
    CHECK(tick(&y)==YZ_FAULT && y.m.reason==YZ_INTERLOCK);
    CHECK(!y.m.core.out.active && yz_field_batch(&y.m)==YZ_BATCH_DISABLE);
    YzPreview stop=plan(&y);
    CHECK(stop.count==(yz_pair(mode) ? 2 : 5));
    for (unsigned i=0;i<stop.count;i++) {
        const YzFrame *f=&stop.frame[i];
        if (f->id==0x200) {
            CHECK(!yz_pair(mode) && !memcmp(f->data,(uint8_t[8]){0},8));
        } else {
            CHECK(f->id>=(yz_pair(mode) ? 7 : 5) && f->id<=8);
            CHECK(!memcmp(f->data,(uint8_t[8]){255,255,255,255,255,255,255,253},8));
        }
    }
}

static void safety_limits(const Case *base)
{
    YzMotion y;
    YzConfig c;
    YzTuning t;
#define BLOCK(change) do { \
        c=base->m.core.cfg; t=base->m.tune; change; \
        CHECK(!yz_motion_init(&y,&c,&t)); \
        CHECK(y.reason==YZ_CONFIG && !y.core.out.active && yz_field_batch(&y)==YZ_BATCH_NONE); \
    } while(0)
    BLOCK(c.field.catch_checked=false);
    BLOCK(c.field.independent_cutoff=false);
    BLOCK(c.field.single_axes_checked=false);
    BLOCK(c.field.watchdog[3]=0);
    BLOCK(c.field.watchdog_test_ms[2]=0);
    BLOCK(c.field.watchdog_min_ms[2]=12);
    BLOCK(c.field.watchdog_test_ms[3]=31);
    BLOCK(c.field.max_watchdog_ms=YZ_RADIO_TIMEOUT_MS);
    BLOCK(c.field.dm_temp[1]=0);
    BLOCK(c.field.clearance_rad=0);
    BLOCK(c.field.speed_trip_radps[3]=10);
    BLOCK(c.field.torque_trip_nm[3]=NAN);
    BLOCK(c.field.assist_limit_nm[0]=.25f);
    BLOCK(c.leg[0].dm.motor.sign=1);
    BLOCK(c.track[0].master_id=3);
    BLOCK(c.wheel[1].bus=2);
    BLOCK(c.dm.serial_master_zero=false);
    BLOCK(c.field.hold_drift_rad=c.field.clearance_rad);
    BLOCK(t.leg_lag_rad=0);
    BLOCK(t.lag_ms=0);
    BLOCK(c.field.phase_ms=0);
    BLOCK(c.field.total_ms=c.field.phase_ms);
    if (yz_pair(base->m.core.cfg.field.mode)) {
        BLOCK(c.field.pair_travel_rad=0);
        BLOCK(c.groups=YZ_ALL);
    } else {
        BLOCK(c.field.sync_checked=false);
        BLOCK(c.field.load_checked=false);
        BLOCK(c.field.support_checked=false);
        BLOCK(t.wheel_power.copper_w=0);
        BLOCK(t.home_rad=-.695f);
        BLOCK(c.leg[1].min_rad=base->m.raised[YZ_UP]+.001f);
        BLOCK(c.field.max_lateral_m=0);
    }
    if (base->m.core.cfg.field.mode==YZ_PAIR_UP_FIRST) {
        BLOCK(c.field.return_margin_rad=0);
        BLOCK(c.field.return_margin_rad=NAN);
        BLOCK(c.field.return_margin_rad=c.field.clearance_rad);
        BLOCK(c.field.return_margin_rad=c.field.pair_travel_rad);
        BLOCK(c.field.return_margin_rad=c.field.pair_travel_rad-c.field.hold_drift_rad);
        BLOCK(c.field.pair_travel_rad=.05f; c.field.hold_drift_rad=.008f);
        BLOCK(c.field.assist_rate_nmps[1]=1);
    } else {
        BLOCK(c.field.return_margin_rad=.015f);
    }
    if (!yz_pair_unloaded(base->m.core.cfg.field.mode)) {
        BLOCK(c.field.load_min_nm[0]=.01f);
        BLOCK(c.field.load_min_nm[0]=2);
        BLOCK(c.field.release_span_rad[1]=0);
        BLOCK(c.field.sync_checked=false);
    }
#undef BLOCK
}

static void transactions(void)
{
    Case x=start(YZ_STEP_200);
    x.m.last_ms=UINT32_MAX-1;
    yz_motion_enter(&x.m,YZ_PREFLIGHT);
    for (unsigned i=0;i<YZ_REG_ROUNDS;i++) {
        x.m.field.check_step=i;
        YzPreview good=plan(&x),p=good;
        YzFieldLink l={0};
        p.frame[0]=p.frame[2]; p.frame[2]=good.frame[0];
        CHECK(!yz_link_begin(&l,&x.m,&x.fb,&p,0));
        p=good; p.frame[1].data[2]=0x55;
        CHECK(!yz_link_begin(&l,&x.m,&x.fb,&p,0));
        CHECK(yz_link_begin(&l,&x.m,&x.fb,&good,0));
        YzFrame f=reply(&good.frame[0],false);
        const uint32_t now=x.m.last_ms;
        CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&f,now,100)==YZ_REPLY);
        CHECK(yz_link_submit(&l,100));
        CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&f,now,200)==YZ_REPLY);
        CHECK(yz_link_tx_ok(&l,250));
        CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&f,now,250)==YZ_REPLY);
        CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&f,now,249)==YZ_REPLY);
        for (unsigned j=0;j<8;++j) {
            YzFrame bad=f;
            bad.data[j]^=1;
            CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&bad,now,300)==
                  (j<4 ? YZ_REPLY : YZ_PROTECTION));
        }
        CHECK(yz_link_expired(&l,now+4,500));
        CHECK(yz_link_expired(&l,now,4000*168));
        CHECK(!yz_link_expired(&l,now+3,4000*168-1));
        CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&f,now,4000*168)==YZ_REPLY);
        CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&f,now+4,500)==YZ_REPLY);
        CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&f,now+3,4000*168-1)==YZ_OK);
        CHECK(!x.fb.receipt.mask && !yz_link_submit(&l,4000*168));
    }
    x.m.field.check_step=8;
    YzPreview p=plan(&x);
    YzFieldLink l={0};
#define RESP(frame) yz_link_reply(&l,&x.m.core,&x.fb,&frame,x.m.last_ms,501)
    CHECK(yz_link_begin(&l,&x.m,&x.fb,&p,0) && yz_link_submit(&l,10));
    CHECK(!yz_link_arbitration(&l,9,11) && !yz_link_arbitration(&l,7,12));
    for (unsigned i=0;i<3;i++) {
        CHECK(yz_link_arbitration(&l,5,60+i*100));
        CHECK(yz_link_submit(&l,100+i*100)==&l.plan.frame[0]);
    }
    CHECK(!yz_link_arbitration(&l,5,444));
    CHECK(yz_link_tx_ok(&l,500));
    YzFrame f=reply(&p.frame[0],false);
    YzFrame bad=f; bad.bus=2; CHECK(RESP(bad)==YZ_REPLY);
    bad=f; bad.id=0x200; CHECK(RESP(bad)==YZ_REPLY);
    bad=f; bad.dlc=7; CHECK(RESP(bad)==YZ_REPLY);
    bad=f; bad.data[0]=7; CHECK(RESP(bad)==YZ_REPLY);
    bad=f; bad.data[1]=0; bad.data[2]=0x33; CHECK(RESP(bad)==YZ_REPLY);
    CHECK(RESP(f)==YZ_OK && RESP(f)==YZ_REPLY);
    CHECK(yz_link_submit(&l,600) && yz_link_tx_ok(&l,800));
    CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&f,x.m.last_ms,860)==YZ_REPLY);
    f=reply(&p.frame[1],true);
    CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&f,x.m.last_ms,861)==YZ_DM_FAULT);
    CHECK(x.fb.dm_trip==0x17 && !x.fb.receipt.mask);
#undef RESP
}

static void interlocks(Case x)
{
    Case b;
#define FAIL(edit,code) do { b=x; edit; CHECK(tick(&b)==YZ_FAULT); \
    CHECK(b.m.reason==code && !b.m.core.out.active && b.m.field.closing && \
          yz_field_batch(&b.m)==YZ_BATCH_DISABLE); } while (0)
    FAIL(b.r.valid=false,YZ_LINK);
    FAIL(b.r.breaks++,YZ_INTERLOCK);
    FAIL(b.r.height=YZ_MIDDLE,YZ_INTERLOCK);
    FAIL(b.r.stick_events++,YZ_INTERLOCK);
    FAIL(b.r.lost++,YZ_INTERLOCK);
    FAIL(b.fb.receipt.stamp_ms--,YZ_REPLY);
    FAIL(b.fb.receipt.mask=13,YZ_REPLY);
    FAIL(b.fb.receipt.kind=YZ_BATCH_ENABLE,YZ_REPLY);
    FAIL(b.fb.leg[1].dm_status=0,YZ_DM_FAULT);
    FAIL(b.fb.leg[1].stamp_ms--,YZ_DM_FAULT);
    FAIL(b.fb.leg[0].mos_temp=60,YZ_PROTECTION);
    CHECK(b.m.lagged_dm==7);
    FAIL(b.fb.leg[1].speed=INFINITY,YZ_PROTECTION);
    CHECK(b.m.lagged_dm==8);
    FAIL(b.fb.leg[0].torque_nm=NAN,YZ_PROTECTION);
    FAIL(b.fb.wheel_trip=1,YZ_PROTECTION);
    FAIL(b.fb.dm_trip=0x87,YZ_PROTECTION);
    FAIL(b.fb.leg[0].position_rad+=.06f,YZ_SKEW);
    CHECK(!b.m.lagged_dm);
    FAIL(b.fb.leg[0].position_rad=1.825f,YZ_POSE);
    FAIL(b.m.field.phase_begin_ms-=5996,YZ_TIMEOUT);
    FAIL(b.m.field.begin_ms-=44996,YZ_TIMEOUT);
    if (yz_pair(x.m.core.cfg.field.mode)) {
        FAIL(b.fb.wheel[3].speed=37,YZ_WHEELS_MISSING);
        FAIL(b.fb.track[0].dm_status=1,YZ_DM_FAULT);
        /* 12 月 18 日落地记录 117250 us。5 号失能，速度约 -0.05128 rad/s。 */
        const YzFrame spike={.bus=1,.dlc=8,.id=0,
            .data={5,0x98,0x63,0x7f,0xc8,0,15,13}};
        FAIL(CHECK(yz_receive(&b.m.core,&b.fb,&spike,b.m.last_ms)),YZ_POSE);
        CHECK(b.m.lagged_dm==5 && !b.fb.dm_trip && plan(&b).count==2);
        FAIL(b.fb.track[1].speed=.05f,YZ_POSE);
        CHECK(b.m.lagged_dm==6);
    }
    b=x;
    b.r.stamp_ms=b.m.last_ms-96;
    CHECK(yz_motion_tick(&b.m,b.m.last_ms+4,&b.r,&b.fb)==YZ_FAULT && b.m.reason==YZ_LINK);
    b=x;
    CHECK(yz_motion_tick(&b.m,b.m.last_ms+5,&b.r,&b.fb)==YZ_FAULT && b.m.reason==YZ_INTERLOCK);
    b=x;
    YzFrame f={.bus=1,.dlc=8,.id=0x204,.data={0xff,0,0,0,0,0,60,0}};
    CHECK(yz_receive(&b.m.core,&b.fb,&f,b.m.last_ms) && b.fb.wheel_trip==8);
    f=(YzFrame){.bus=1,.dlc=8,.data={0x17,135,1,128,8,0,25,65}};
    CHECK(yz_receive(&b.m.core,&b.fb,&f,b.m.last_ms) && b.fb.dm_trip==0x17);
    YzPreview p=plan(&x);
    YzFieldLink l={0};
    const bool pair=yz_pair(x.m.core.cfg.field.mode);
    CHECK(yz_link_begin(&l,&x.m,&x.fb,&p,0));
    l=(YzFieldLink){0};
    if (pair) {
        CHECK(p.count==4 && p.frame[1].id==7 && p.frame[3].id==8);
        p.frame[0].id=5;
    } else {
        CHECK(p.count==5 && p.frame[0].id==0x200);
        p.frame[0].data[1]^=1;
    }
    CHECK(!yz_link_begin(&l,&x.m,&x.fb,&p,0));
    p=plan(&x);
    p.frame[p.count-1].data[0]=0;
    CHECK(!yz_link_begin(&l,&x.m,&x.fb,&p,0));
    p=plan(&x);
    memset(p.frame[p.count-1].data,0xff,8);
    p.frame[p.count-1].data[7]=0xfe;
    CHECK(!yz_link_begin(&l,&x.m,&x.fb,&p,0));
#undef FAIL
}

/* Check every overlapping 16-round window against the all-axis stop logic.
 * The four disabled replies in each round are recorded. The radio, wheels,
 * initial disable acknowledgements and 4 ms scheduler are fixed test inputs. */
static void four_axis_windows(const char *path)
{
    FILE *file=fopen(path,"rb");
    const unsigned char header[8]={0,16,0,0,0,0,0,0};
    unsigned char row[64];
    CHECK(file && fread(row,1,8,file)==8 && !memcmp(row,header,8));
    Case base=running(YZ_STEP_200);
    base.r.enabled=false;
    CHECK(tick(&base)==YZ_DISABLING && !base.m.core.out.active);
    batch(&base,YZ_BATCH_DISABLE);
    CHECK(tick(&base)==YZ_DISABLING && base.m.field.disabled && !base.m.field.stopped);
    YzFrame history[YZ_STILL_ROUNDS][4];
    unsigned quiet=0, windows=0;
    for (unsigned k=0;k<1024;k++) {
        CHECK(fread(row,1,sizeof row,file)==sizeof row);
        for (unsigned i=0;i<4;i++) {
            YzFrame *f=&history[k%YZ_STILL_ROUNDS][i];
            *f=(YzFrame){.bus=1,.dlc=8,.id=0};
            memcpy(f->data,row+i*16+8,8);
            CHECK(f->data[0]==i+5);
        }
        if (k+1<YZ_STILL_ROUNDS) continue;
        Case x=base;
        for (unsigned n=0;n<YZ_STILL_ROUNDS;n++) {
            for (unsigned i=0;i<4;i++) {
                const YzFrame *f=&history[(k+1+n)%YZ_STILL_ROUNDS][i];
                CHECK(yz_receive(&x.m.core,&x.fb,f,x.m.last_ms+1));
            }
            x.fb.receipt=(YzReceipt){YZ_BATCH_STOP_POLL,x.m.last_ms,YZ_ALL_DM};
            YzStage stage=tick(&x);
            CHECK(!x.m.core.out.active && (stage==YZ_DISABLING ||
                  (stage==YZ_LOCKED && n+1==YZ_STILL_ROUNDS && x.m.field.stopped)));
        }
        ++windows;
        if (x.m.field.stopped) ++quiet;
    }
    CHECK(fgetc(file)==EOF && !ferror(file) && !fclose(file));
    printf("{\"windows\":%u,\"quiet\":%u,\"interrupted\":%u}\n",windows,quiet,windows-quiet);
}

static void shutdown_tests(Case x)
{
    x.r.enabled=false;
    CHECK(tick(&x)==YZ_DISABLING && !x.m.core.out.active && x.m.field.closing);
    Case lost=x;
    CHECK(tick(&lost)==YZ_FAULT && lost.m.reason==YZ_UNCONFIRMED);
    CHECK(yz_field_batch(&lost.m)==YZ_BATCH_DISABLE);
    const bool pair=yz_pair(x.m.core.cfg.field.mode);
    YzPreview p=plan(&x),retry=plan(&lost);
    unsigned j=pair ? 0 : 1;
    CHECK(p.frame[j].id!=retry.frame[j].id && p.frame[j].data[7]==0xfd);
    YzFieldLink l={0};
    CHECK(yz_link_begin(&l,&x.m,&x.fb,&p,0));
    if (!pair) CHECK(yz_link_submit(&l,1) && yz_link_tx_ok(&l,100));
    CHECK(yz_link_submit(&l,200) && yz_link_tx_ok(&l,350));
    const YzFrame f=reply(&p.frame[j],false);
    const uint32_t late=200+YZ_OFF_SLOT_US*168;
    CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&f,x.m.last_ms,late)==YZ_REPLY);
    yz_link_progress_stop(&l,late);
    CHECK(l.index==j+1 && !l.request.mask && l.phase==YZ_LINK_NEXT);
    batch(&x,YZ_BATCH_DISABLE);
    /* 完整批次标志不能代替每台电机的失能回执。 */
    for (unsigned id=7;id<=8;id++) {
        Case partial=x;
        partial.fb.fd_replies&=~(1u<<(id-5));
        CHECK(tick(&partial)==YZ_FAULT && partial.m.reason==YZ_UNCONFIRMED);
        CHECK(!partial.m.field.disabled && !partial.m.field.stopped &&
              !partial.m.core.out.active && yz_field_batch(&partial.m)==YZ_BATCH_DISABLE);
    }
    x.r.valid=false;
    CHECK(tick(&x)==YZ_DISABLING && x.m.field.disabled && !x.m.field.stopped);
    batch(&x,YZ_BATCH_STOP_POLL);
    x.fb.leg[0].speed=.06f;
    CHECK(tick(&x)==YZ_DISABLING && !x.m.field.quiet_rounds);
    for (unsigned axis=0;axis<4;axis++) {
        Case drift=x;
        const float reference=axis<2 ? x.fb.track[axis].position_rad : x.fb.leg[axis-2].position_rad;
        for (unsigned k=1;k<=16;k++) {
            batch(&drift,YZ_BATCH_STOP_POLL);
            YzSample *d=axis<2 ? &drift.fb.track[axis] : &drift.fb.leg[axis-2];
            d->position_rad=reference+(k==2 ? -1.f : k==16 ? 1.f : 0.f)*25.f/65535;
            CHECK(tick(&drift)==YZ_DISABLING && !drift.m.field.stopped);
            CHECK(drift.m.field.quiet_rounds==(k==16 ? 0 : k));
        }
    }
    for (unsigned i=1;i<=16;i++) {
        batch(&x,YZ_BATCH_STOP_POLL);
        if (i==16) {
            Case gap=x;
            gap.m.stage=YZ_FAULT;
            gap.m.reason=YZ_LINK;
            CHECK(yz_motion_tick(&gap.m,gap.m.last_ms+8,&gap.r,&gap.fb)==YZ_FAULT);
            CHECK(!gap.m.field.quiet_rounds && !gap.m.field.stopped && !gap.m.field.disabled);
            CHECK(yz_field_batch(&gap.m)==YZ_BATCH_DISABLE);
        }
        CHECK(tick(&x)==(i==16 ? YZ_LOCKED : YZ_DISABLING));
    }
    CHECK(x.m.field.stopped && !x.m.field.complete && !plan(&x).count);
}

/* Each input is an independent controller boundary snapshot. No commanded
 * quantity is integrated into a new measurement in this file. */
static void pose(Case *b,float q)
{
    /* Split independent snapshots. Fixed counts over 300 ms of continuous
     * forward demand must be treated as a stall, not progress. */
    memset(b->m.core.wheel_axis,0,sizeof b->m.core.wheel_axis);
    memset(b->m.core.track_axis,0,sizeof b->m.core.track_axis);
    for (int i=0;i<2;i++) {
        const YzLeg *l=&b->m.core.cfg.leg[i];
        const float p=l->zero_rad+l->dm.motor.sign*q;
        b->fb.leg[i].position_rad=b->m.core.out.leg_rad[i]=p;
        b->m.core.leg_axis[i].last_angle=p;
        b->m.target[i]=q;
        b->fb.leg[i].speed=0;
    }
}
static void load(Case *b,bool loaded)
{
    b->fb.leg[0].torque_nm=loaded ? .18f : 0;
    b->fb.leg[1].torque_nm=-b->fb.leg[0].torque_nm;
}
static YzStage measurement(Case *x)
{
    for (unsigned i=0;i<2;i++)
        x->fb.leg[i].stamp_ms=x->fb.track[i].stamp_ms=x->m.last_ms+1;
    x->fb.receipt=(YzReceipt){YZ_BATCH_CONTROL,x->m.last_ms,15};
    YzStage stage=tick(x);
    return stage;
}
static void expect_still(Case *b,YzStage s,unsigned n)
{
    for (unsigned i=0;i<n;i++) CHECK(measurement(b)==s);
}
static void confirm(Case *b,YzStage from,YzStage to)
{
    b->r.confirm=b->r.proceed=true;
    expect_still(b,from,30);
    CHECK(!b->m.field.confirm_armed);
    b->r.proceed=b->r.confirm=false;
    b->r.pauses++;
    CHECK(measurement(b)==from && b->m.field.confirm_armed);
    b->r.proceed=true;
    CHECK(measurement(b)==from && b->m.field.confirm_armed);
    b->r.confirm=true;
    CHECK(measurement(b)==to);
    b->r.confirm=false;
}
static void done(Case *b)
{
    CHECK(!b->m.core.out.active && !b->m.field.stopped && b->m.field.complete);
    Case bad=*b;
    batch(&bad,YZ_BATCH_DISABLE);
    bad.fb.leg[0].position_rad+=.012f;
    CHECK(tick(&bad)==YZ_FAULT && bad.m.reason==YZ_LOAD && !bad.m.field.complete);
    for (int i=0;i<16;i++) {
        batch(&bad,YZ_BATCH_STOP_POLL);
        CHECK(tick(&bad)==YZ_FAULT);
    }
    CHECK(bad.m.field.stopped && !bad.m.field.complete);
    batch(b,YZ_BATCH_DISABLE);
    CHECK(tick(b)==YZ_DISABLING);
    if (tracing) {
        /* Stillness starts a tick later. The extra disabled reply is valid. */
        batch(b,YZ_BATCH_STOP_POLL);
        b->fb.wheel[0].speed=40;
        CHECK(tick(b)==YZ_DISABLING && !b->m.field.quiet_rounds);
        b->fb.wheel[0].speed=0;
    }
    for (int i=0;i<16;i++) {
        batch(b,YZ_BATCH_STOP_POLL);
        if (i==15) {
            bad=*b;
            bad.fb.dm_trip=7;
            CHECK(tick(&bad)==YZ_FAULT && bad.m.reason==YZ_PROTECTION);
            bad=*b;
            bad.fb.encoder[0].counts+=10000;
            CHECK(tick(&bad)==YZ_FAULT && bad.m.reason==YZ_LOAD);
            if (yz_pair(b->m.core.cfg.field.mode)) {
                /* 停机前、后各移动不到 10 mm，但相对开测起点已超限。 */
                bad=*b;
                bad.m.field.before_off_wheels[1].counts+=2000;
                bad.fb.encoder[1].counts+=4000;
                CHECK(tick(&bad)==YZ_FAULT && bad.m.reason==YZ_LOAD && !bad.m.field.complete);
                bad=*b;
                bad.m.field.before_off[1]+=.003f;
                bad.fb.track[1].position_rad+=.006f;
                CHECK(tick(&bad)==YZ_FAULT && bad.m.reason==YZ_LOAD && bad.m.lagged_dm==6);
            }
        }
        CHECK(tick(b)==(i==15 ? YZ_DONE : YZ_DISABLING));
    }
    CHECK(b->m.field.stopped && !plan(b).count && b->m.field.disabled);
    CHECK(tick(b)==YZ_DONE && !plan(b).count);
}

/* 固定输入序列，低于速度保护阈值的慢移仍要按起点累计检查。 */
static void pair_stationary(const Case *base)
{
    Case pause=*base;
    pause.r.proceed=true;
    CHECK(measurement(&pause)==YZ_PAIR_EXTEND);
    pause.r.proceed=false;
    pause.r.pauses++;
    CHECK(measurement(&pause)==YZ_PAIR_EXTEND && pause.m.paused);
    pause.fb.encoder[1].counts-=4000;
    CHECK(measurement(&pause)==YZ_FAULT && pause.m.reason==YZ_TRAVEL);
    CHECK(!pause.m.core.out.active && yz_field_batch(&pause.m)==YZ_BATCH_DISABLE);
    for (unsigned i=0;i<4;i++) {
        Case x=*base;
        x.fb.wheel[i].speed=i%2 ? -22 : 22;
        for (unsigned k=1;k<=280;k++) {
            x.fb.encoder[i].counts+=i%2 ? -12 : 12;
            float delta;
            CHECK(yz_count_delta(x.fb.encoder[i].counts,base->fb.encoder[i].counts,
                                 x.m.core.cfg.wheel_reduction,&delta));
            if (fabsf(delta)*x.m.core.cfg.geometry.WheelRadiusM >= .01f) {
                CHECK(measurement(&x)==YZ_FAULT && x.m.reason==YZ_TRAVEL);
                break;
            }
            CHECK(measurement(&x)==YZ_PAIR_WAIT);
        }
        CHECK(!x.m.core.out.active && yz_field_batch(&x.m)==YZ_BATCH_DISABLE);
        x=*base;
        x.fb.encoder[i].epoch++;
        CHECK(measurement(&x)==YZ_FAULT && x.m.reason==YZ_WHEELS_MISSING);
    }
    for (unsigned i=0;i<2;i++) {
        Case x=*base;
        const float step=(i ? -25.f : 25.f)/65535.f;
        x.fb.track[i].speed=i ? -.02198f : .02198f;
        for (unsigned k=1;k<=56;k++) {
            x.fb.track[i].position_rad=base->fb.track[i].position_rad+step*(k/4);
            CHECK(measurement(&x)==(k==56 ? YZ_FAULT : YZ_PAIR_WAIT));
        }
        CHECK(!x.m.core.out.active && x.m.reason==YZ_TRAVEL && x.m.lagged_dm==5+i);
        CHECK(yz_field_batch(&x.m)==YZ_BATCH_DISABLE);
    }
}

static void pair_progress(Case x)
{
    x.r.proceed=true;
    CHECK(measurement(&x)==YZ_PAIR_EXTEND);
    for (unsigned returning=0;returning<2;returning++) {
        const float dir=yz_pair_direction(x.m.core.cfg.field.mode,returning);
        for (unsigned fast=0;fast<2;fast++) {
            Case a=x;
            yz_motion_enter(&a.m,returning ? YZ_PAIR_RETURN : YZ_PAIR_EXTEND);
            const float *origin=returning ? a.m.field.turnaround : a.m.field.origin;
            float q[2]={origin[0]+dir*.01f,origin[1]+dir*.01f};
            q[fast]+=dir*.005f;
            YzCommand command={0};
            CHECK(yz_pair_tick(&a.m,&a.r,&a.fb,q,4,&command)==YZ_OK);
            CHECK(fabsf(a.m.target[fast]-q[fast])<1e-6f);
            CHECK((a.m.target[1-fast]-q[1-fast])*dir>0);
            q[fast]-=dir*.005f;
            CHECK(yz_pair_tick(&a.m,&a.r,&a.fb,q,4,&command)==YZ_TRAVEL);
            CHECK(a.m.lagged_dm==fast+7);
        }
    }
    /* 两侧同时倒退，绝对角差和相对行程差都不超限。 */
    const float q=x.m.field.origin[0];
    const float dir=yz_pair_direction(x.m.core.cfg.field.mode,false);
    pose(&x,q+dir*.02f);
    CHECK(measurement(&x)==YZ_PAIR_EXTEND);
    Case sa=x;
    sa.r.enabled=false;
    CHECK(measurement(&sa)==YZ_DISABLING && !sa.m.core.out.active);
    CHECK(plan(&sa).count==2 && yz_field_batch(&sa.m)==YZ_BATCH_DISABLE);
    Case one=x;
    one.fb.leg[0].position_rad+=.042f;
    CHECK(measurement(&one)==YZ_FAULT && one.m.reason==YZ_SKEW && !one.m.core.out.active);
    pose(&x,q+dir*.015f);
    CHECK(measurement(&x)==YZ_FAULT && x.m.reason==YZ_TRAVEL && !x.m.core.out.active);
    CHECK(yz_field_batch(&x.m)==YZ_BATCH_DISABLE);
}

/* A common reversal has no skew. Exercise pause and return independently
 * of the motor tracking timeout, with fresh feedback on every tick. */
static void reverse_stroke(Case base)
{
    for (unsigned returning=0;returning<2;returning++) {
        for (unsigned axes=1;axes<=3;axes++) {
            Case x=base;
            x.r.proceed=true;
            yz_motion_enter(&x.m,returning ? YZ_PAIR_RETURN : YZ_PAIR_EXTEND);
            float dir=yz_pair_direction(x.m.core.cfg.field.mode,returning);
            const float *start=returning ? x.m.field.turnaround : x.m.field.origin;
            float distance=returning && x.m.core.cfg.field.mode==YZ_PAIR_UP_FIRST ? .01f : .02f;
            float q[2]={start[0]+dir*distance,start[1]+dir*distance};
            YzCommand cmd={0};
            CHECK(yz_pair_tick(&x.m,&x.r,&x.fb,q,4,&cmd)==YZ_OK);
            for (unsigned i=0;i<2;i++) if (axes&(1u<<i)) q[i]-=dir*.002f;
            x.r.proceed=false;
            CHECK(yz_pair_tick(&x.m,&x.r,&x.fb,q,4,&cmd)==YZ_OK && x.m.paused);
            for (unsigned i=0;i<2;i++) if (axes&(1u<<i)) q[i]-=dir*.003f;
            CHECK(yz_pair_tick(&x.m,&x.r,&x.fb,q,4,&cmd)==YZ_TRAVEL);
            CHECK(x.m.lagged_dm==(axes==3 ? 0 : axes+6));
        }
    }
}

static void paired(Case x)
{
    if (tracing) trace_source=&x;
    const bool loaded=x.m.core.cfg.field.mode==YZ_PAIR_LOAD;
    x.r.proceed=true;
    CHECK(measurement(&x)==YZ_PAIR_EXTEND);
    Case pause=x;
    pause.r.proceed=false;
    pause.r.pauses++;
    CHECK(measurement(&pause)==YZ_PAIR_EXTEND && pause.m.paused);
    pause.r.proceed=true;
    CHECK(measurement(&pause)==YZ_PAIR_EXTEND && pause.m.paused);
    pause.r.confirm=true;
    CHECK(measurement(&pause)==YZ_PAIR_EXTEND && !pause.m.paused);
    const float q=x.m.field.origin[0];
    pose(&x,q-.05f);
    expect_still(&x,YZ_PAIR_EXTEND,14);
    CHECK(measurement(&x)==YZ_PAIR_HOLD);
    Case drift=x;
    drift.fb.leg[0].position_rad-=.005f;
    CHECK(measurement(&drift)==YZ_FAULT && drift.m.reason==YZ_LOAD);
    if (loaded) {
        expect_still(&x,YZ_PAIR_HOLD,30);
        x.fb.leg[1].torque_nm=-.18f;
        expect_still(&x,YZ_PAIR_HOLD,30);
        x.fb.leg[0].torque_nm=-.18f;
        expect_still(&x,YZ_PAIR_HOLD,30);
    }
    load(&x,loaded);
    expect_still(&x,YZ_PAIR_HOLD,24);
    CHECK(measurement(&x)==YZ_PAIR_CONFIRM);
    drift=x;
    load(&drift,!loaded);
    CHECK(measurement(&drift)==YZ_FAULT && drift.m.reason==YZ_LOAD);
    confirm(&x,YZ_PAIR_CONFIRM,YZ_PAIR_RETURN);
    CHECK(x.m.field.load_observed==loaded);
    Case reverse=x;
    pose(&reverse,q-.025f);
    CHECK(measurement(&reverse)==YZ_PAIR_RETURN);
    pose(&reverse,q-.030f);
    CHECK(measurement(&reverse)==YZ_FAULT && reverse.m.reason==YZ_TRAVEL);
    CHECK(!reverse.m.lagged_dm && !reverse.m.core.out.active);
    CHECK(yz_field_batch(&reverse.m)==YZ_BATCH_DISABLE && plan(&reverse).count==2);
    if (loaded) {
        drift=x;
        drift.fb.leg[1].torque_nm=0;
        CHECK(measurement(&drift)==YZ_FAULT && drift.m.reason==YZ_LOAD);
    }
    pose(&x,q);
    CHECK(measurement(&x)==YZ_PAIR_SETTLE);
    load(&x,true);
    expect_still(&x,YZ_PAIR_SETTLE,30);
    CHECK(!x.m.field.confirm_armed);
    load(&x,false);
    confirm(&x,YZ_PAIR_SETTLE,YZ_DISABLING);
    done(&x);
    trace_source=NULL;
}

static void up_limits(void)
{
    for (unsigned i=0;i<2;i++) {
        Case x=start(YZ_PAIR_UP_FIRST);
        if (i) x.m.core.cfg.leg[i].max_rad=-.72f;
        else x.m.core.cfg.leg[i].min_rad=-.75f;
        CHECK(tick(&x)==YZ_READY);
        x.r.enabled=true;
        CHECK(tick(&x)==YZ_PREFLIGHT);
        for (unsigned k=0;k<8;k++) {
            batch(&x,YZ_BATCH_REG);
            CHECK(tick(&x)==YZ_PREFLIGHT);
        }
        batch(&x,YZ_BATCH_OFF_POLL);
        CHECK(tick(&x)==YZ_FAULT && x.m.reason==YZ_POSE && x.m.lagged_dm==7+i);
        CHECK(!x.m.field.engaged && !x.m.core.out.active && !plan(&x).count);
    }
}

static void pair_cutoff(Case x)
{
    x.r.proceed=true;
    CHECK(measurement(&x)==YZ_PAIR_EXTEND);
    for (unsigned ret=0;ret<2;ret++) {
        Case a=x;
        const YzStage stage=ret ? YZ_PAIR_RETURN : YZ_PAIR_EXTEND;
        if (ret) {
            pose(&a,a.m.field.turnaround[0]);
            yz_motion_enter(&a.m,stage);
        }
        CHECK(measurement(&a)==stage);
        for (unsigned side=0;side<2;side++) {
            Case lag=a;
            lag.m.leg_ms[side]=lag.m.tune.lag_ms-YZ_TICK_MS;
            lag.m.core.out.leg_rad[side]=lag.fb.leg[side].position_rad+
                lag.m.core.cfg.leg[side].dm.motor.sign*yz_pair_direction(
                    lag.m.core.cfg.field.mode,ret)*(lag.m.tune.leg_lag_rad+.001f);
            CHECK(measurement(&lag)==YZ_FAULT && lag.m.reason==YZ_LEG_LAG);
            CHECK(lag.m.lagged_dm==7+side && !lag.m.core.out.active);
            CHECK(yz_field_batch(&lag.m)==YZ_BATCH_DISABLE && plan(&lag).count==2);
            Case dropout=a;
            dropout.fb.leg[side].valid=false;
            CHECK(measurement(&dropout)==YZ_FAULT && !dropout.m.core.out.active);
            CHECK(dropout.m.lagged_dm==7+side && yz_field_batch(&dropout.m)==YZ_BATCH_DISABLE);
        }
        a.r.enabled=false;
        CHECK(measurement(&a)==YZ_DISABLING && !a.m.core.out.active);
        YzPreview p=plan(&a);
        CHECK(p.count==2 && p.frame[0].id==7 && p.frame[1].id==8);
        CHECK(p.frame[0].data[7]==0xfd && p.frame[1].data[7]==0xfd);
    }
}

static void up_first(Case x)
{
    if (tracing) trace_source=&x;
    const float q=x.m.field.origin[0];
    x.r.proceed=true;
    CHECK(measurement(&x)==YZ_PAIR_EXTEND);
    CHECK(measurement(&x)==YZ_PAIR_EXTEND);
    CHECK(x.m.core.out.leg_rad[0]<x.fb.leg[0].position_rad);
    CHECK(x.m.core.out.leg_rad[1]>x.fb.leg[1].position_rad);
    pose(&x,q+.030f);
    expect_still(&x,YZ_PAIR_EXTEND,14);
    CHECK(measurement(&x)==YZ_PAIR_HOLD);
    load(&x,false);
    expect_still(&x,YZ_PAIR_HOLD,24);
    CHECK(measurement(&x)==YZ_PAIR_CONFIRM);
    confirm(&x,YZ_PAIR_CONFIRM,YZ_PAIR_RETURN);
    CHECK(!x.m.field.load_observed && measurement(&x)==YZ_PAIR_RETURN);
    CHECK(x.m.core.out.leg_rad[0]>x.fb.leg[0].position_rad);
    CHECK(x.m.core.out.leg_rad[1]<x.fb.leg[1].position_rad);
    for (unsigned i=0;i<2;i++)
        CHECK(x.m.target[i]>=x.m.field.origin[i]+.015f-1e-6f);
    Case cut=x;
    pose(&cut,q);
    CHECK(measurement(&cut)==YZ_FAULT && cut.m.reason==YZ_TRAVEL);
    CHECK(!cut.m.core.out.active && yz_field_batch(&cut.m)==YZ_BATCH_DISABLE);
    pose(&x,q+.015f);
    CHECK(measurement(&x)==YZ_PAIR_SETTLE);
    confirm(&x,YZ_PAIR_SETTLE,YZ_DISABLING);
    Case back=x;
    batch(&back,YZ_BATCH_DISABLE);
    /* A near-start reference cannot mask contact with the original support. */
    const YzLeg *left=&back.m.core.cfg.leg[0];
    back.m.field.before_off[2]=back.fb.leg[0].position_rad=
        left->zero_rad+left->dm.motor.sign*back.m.field.origin[0];
    CHECK(tick(&back)==YZ_FAULT && back.m.reason==YZ_LOAD && !back.m.field.complete);
    done(&x);
    trace_source=NULL;
}

static void contact(Case *b,float nm)
{
    for (unsigned i=0;i<2;i++) {
        const float sign=b->m.core.cfg.track[i].motor.sign;
        b->fb.track[i].torque_nm=-nm*sign;
        b->fb.track[i].speed=yz_track_motor_radps(b->m.tune.pulley_radps)*sign;
        b->m.core.out.track_radps[i]=b->m.core.track_axis[i].nominal=b->fb.track[i].speed;
    }
}
static void track_pacing(Case x)
{
    x.r.proceed=true;
    CHECK(measurement(&x)==YZ_SEEK);
    x.m.pulley_radps=1.f;
    x.m.body.ForwardMps=.02f;
    for (unsigned i=0;i<2;i++) {
        const float speed=i ? 2.f : -2.f;
        x.m.core.track_axis[i].nominal=x.m.core.out.track_radps[i]=speed;
        x.fb.track[i].speed=speed;
    }
    for (unsigned slow=0;slow<2;slow++) {
        Case a=x;
        /* Neither side alone exceeds the limit. After sign correction their
         * disagreement exceeds it, including when the slower side is inside
         * the half-limit used by the acceleration guard. */
        Case split=x;
        split.fb.track[slow].speed*=.7f;
        split.fb.track[1-slow].speed*=1.55f;
        CHECK(measurement(&split)==YZ_SEEK && split.m.pulley_radps==1.f);
        CHECK(split.m.body.ForwardMps==.02f && !split.m.track_ms[slow]);
        CHECK(split.m.track_split_ms==4);
        Case stop=split;
        stop.r.enabled=false;
        CHECK(measurement(&stop)==YZ_DISABLING && !stop.m.core.out.active);
        split.fb.track[1-slow].speed=x.fb.track[1-slow].speed;
        CHECK(measurement(&split)==YZ_SEEK && split.m.pulley_radps>1.f);
        CHECK(!split.m.track_split_ms);
        a.fb.track[slow].speed*=.5f;
        CHECK(measurement(&a)==YZ_SEEK && a.m.pulley_radps==1.f);
        CHECK(a.m.body.ForwardMps==.02f && a.m.track_ms[slow]==4);
        Case over=a;
        over.m.track_ms[slow]=over.m.tune.lag_ms-4;
        CHECK(measurement(&over)==YZ_FAULT && over.m.reason==YZ_TRACK_LAG);
        CHECK(over.m.lagged_dm==slow+5 && !over.m.core.out.active);
        Case sa=a;
        sa.r.enabled=false;
        CHECK(measurement(&sa)==YZ_DISABLING && !sa.m.core.out.active);
        CHECK(yz_field_batch(&sa.m)==YZ_BATCH_DISABLE && plan(&sa).count==5);
        a.fb.track[slow].speed=x.fb.track[slow].speed;
        CHECK(measurement(&a)==YZ_SEEK && !a.m.track_ms[slow]);
        CHECK(a.m.pulley_radps>1.f && a.m.pulley_radps<1.046f && a.m.body.ForwardMps>.02f);
        CHECK(a.m.core.out.track_radps[0]<0 && a.m.core.out.track_radps[1]>0);
    }
}

static void step(Case x)
{
    if (tracing) trace_source=&x;
    x.r.proceed=true;
    CHECK(measurement(&x)==YZ_SEEK);
    x.m.pulley_radps=x.m.tune.pulley_radps;
    contact(&x,0);
    Case divergent=x;
    divergent.fb.track[0].speed+=.9f;
    divergent.fb.track[1].speed+=.9f;
    const float previous=divergent.m.body.ForwardMps;
    for (unsigned ms=4;ms<x.m.tune.lag_ms;ms+=4) {
        CHECK(measurement(&divergent)==YZ_SEEK && !divergent.m.free_running);
        CHECK(divergent.m.body.ForwardMps<=previous);
    }
    CHECK(measurement(&divergent)==YZ_FAULT && divergent.m.reason==YZ_TRACK_LAG);
    CHECK(!divergent.m.core.out.active && !divergent.m.lagged_dm);
    expect_still(&x,YZ_SEEK,12);
    CHECK(x.m.free_running);
    Case bad=x;
    contact(&bad,-1.2f);
    bad.m.load_ms=96;
    CHECK(measurement(&bad)==YZ_FAULT && bad.m.reason==YZ_CONTACT);
    bad=x;
    bad.fb.track[1].torque_nm=1.2f;
    bad.m.load_ms=96;
    CHECK(measurement(&bad)==YZ_FAULT && bad.m.reason==YZ_CONTACT);
    contact(&x,1.2f);
    expect_still(&x,YZ_SEEK,16);
    CHECK(measurement(&x)==YZ_LIFT);
    for (unsigned axes=1;axes<=3;axes++) {
        Case rollback=x;
        pose(&rollback,-1.f);
        CHECK(measurement(&rollback)==YZ_LIFT);
        rollback.r.proceed=false;
        rollback.r.pauses++;
        for (unsigned i=0;i<2;i++) if (axes&(1u<<i))
            rollback.fb.leg[i].position_rad+=.002f*rollback.m.core.cfg.leg[i].dm.motor.sign;
        CHECK(measurement(&rollback)==YZ_LIFT && rollback.m.paused);
        for (unsigned i=0;i<2;i++) if (axes&(1u<<i))
            rollback.fb.leg[i].position_rad+=.003f*rollback.m.core.cfg.leg[i].dm.motor.sign;
        CHECK(measurement(&rollback)==YZ_FAULT && rollback.m.reason==YZ_TRAVEL);
        CHECK(rollback.m.lagged_dm==(axes==3 ? 0 : axes+6));
        CHECK(!rollback.m.core.out.active && yz_field_batch(&rollback.m)==YZ_BATCH_DISABLE);
    }
    /* Opposite errors within individual tolerance must stop the lift ramp,
     * even if both tracks report contact. */
    for (int side=0;side<2;side++) {
        Case split=x;
        pose(&split,-1.f);
        contact(&split,1.2f);
        const float delta=side ? -.9f : .9f;
        split.fb.track[0].speed+=delta;
        split.fb.track[1].speed+=delta;
        const YzOutput before=split.m.core.out;
        CHECK(measurement(&split)==YZ_LIFT);
        for (unsigned i=0;i<2;i++) {
            CHECK(fabsf(split.m.core.out.leg_rad[i]-before.leg_rad[i])<1e-6f);
            CHECK(fabsf(split.m.core.out.leg_wire_radps[i])<1e-5f);
        }
        CHECK(split.m.lift_wait_tracks && !split.m.loaded_m && !split.m.field.past_edge && !split.m.dwelling);
        Case drift=split;
        drift.fb.leg[0].position_rad+=.0025f;
        CHECK(measurement(&drift)==YZ_LIFT && drift.m.lift_wait_tracks);
        drift.fb.leg[0].position_rad+=.0025f;
        contact(&drift,1.2f);
        CHECK(measurement(&drift)==YZ_FAULT && drift.m.reason==YZ_LOAD);
        Case timeout=split;
        timeout.m.track_split_ms=timeout.m.tune.lag_ms-4;
        CHECK(measurement(&timeout)==YZ_FAULT && timeout.m.reason==YZ_TRACK_LAG);
        CHECK(!timeout.m.core.out.active);
        Case off=split;
        off.r.enabled=false;
        CHECK(measurement(&off)==YZ_DISABLING && !off.m.core.out.active);
        contact(&split,1.2f);
        CHECK(measurement(&split)==YZ_LIFT && !split.m.lift_wait_tracks);
        for (unsigned i=0;i<2;i++)
            CHECK((split.m.core.out.leg_rad[i]-before.leg_rad[i])*
                    split.m.core.cfg.leg[i].dm.motor.sign<0);
    }
    bad=x;
    pose(&bad,-1.806f);
    CHECK(measurement(&bad)==YZ_LIFT);
    YzFieldLink l={0};
    YzPreview headroom=plan(&bad);
    CHECK(yz_link_begin(&l,&bad.m,&bad.fb,&headroom,0));
    CHECK(fabsf(bad.m.core.out.leg_wire_radps[0])<.51f);
    bad=x;
    bad.r.proceed=false;
    bad.r.pauses++;
    bad.m.stop_start_m=bad.m.loaded_m=bad.m.distance_m=.045f;
    CHECK(measurement(&bad)==YZ_LIFT && bad.m.loaded_m==0 && bad.m.paused);
    CHECK(fabsf(bad.m.core.out.track_radps[0])<6 && fabsf(bad.m.core.out.track_radps[0])>0);
    headroom=plan(&bad);
    l=(YzFieldLink){0};
    CHECK(yz_link_begin(&l,&bad.m,&bad.fb,&headroom,0));
    bad=x;
    bad.m.core.wheel_axis[0].blocked_ms=296;
    bad.m.core.wheel_axis[0].expected_travel=.05f;
    CHECK(measurement(&bad)==YZ_FAULT && bad.m.core.stalled_id==1);
    pose(&x,x.m.raised[YZ_UP]);
    x.m.loaded_m=x.m.distance_m=.06f;
    contact(&x,0);
    load(&x,false);
    expect_still(&x,YZ_LIFT,31);
    load(&x,true);
    bad=x;
    CHECK(measurement(&bad)==YZ_LIFT && bad.m.field.past_edge);
    bad.r.proceed=false;
    bad.r.pauses++;
    CHECK(measurement(&bad)==YZ_LIFT && bad.m.loaded_m>=.05f && bad.m.paused);
    expect_still(&x,YZ_LIFT,26);
    CHECK(measurement(&x)==YZ_CROSS && x.m.field.load_observed);
    bad=x;
    bad.fb.leg[1].torque_nm=0;
    CHECK(measurement(&bad)==YZ_FAULT && bad.m.reason==YZ_LOAD);
    bad=x;
    bad.m.field.yaw_rad=.07f;
    CHECK(measurement(&bad)==YZ_FAULT && bad.m.reason==YZ_TRAVEL);
    x.m.distance_m=x.m.tune.transfer_m;
    CHECK(measurement(&x)==YZ_SETTLE);
    x.fb.track[0].speed=x.fb.track[1].speed=x.m.pulley_radps=0;
    x.m.body.ForwardMps=0;
    expect_still(&x,YZ_SETTLE,17);
    CHECK(x.m.settled);
    bad=x;
    bad.fb.leg[0].torque_nm=0;
    CHECK(measurement(&bad)==YZ_FAULT && bad.m.reason==YZ_LOAD);
    pose(&x,x.m.support[YZ_UP]);
    expect_still(&x,YZ_SETTLE,28);
    load(&x,false);
    expect_still(&x,YZ_SETTLE,26);
    CHECK(measurement(&x)==YZ_CONFIRM);
    confirm(&x,YZ_CONFIRM,YZ_RETRACT);
    CHECK(x.m.field.guide_observed);
    bad=x;
    bad.r.proceed=false;
    bad.r.pauses++;
    CHECK(measurement(&bad)==YZ_CONFIRM && bad.m.field.reconfirm &&
          !bad.m.field.guide_observed);
    bad.fb.leg[0].position_rad+=.005f;
    CHECK(measurement(&bad)==YZ_FAULT && bad.m.reason==YZ_SUPPORT);
    x.fb.leg[0].torque_nm=.18f;
    CHECK(measurement(&x)==YZ_CONFIRM && x.m.field.reconfirm && !x.m.field.guide_observed);
    load(&x,false);
    confirm(&x,YZ_CONFIRM,YZ_RETRACT);
    pose(&x,x.m.tune.home_rad);
    expect_still(&x,YZ_RETRACT,16);
    CHECK(measurement(&x)==YZ_EXIT);
    x.m.distance_m=x.m.core.cfg.geometry.WheelbaseM-YZ_GUIDE_BEHIND_M+.08f;
    CHECK(measurement(&x)==YZ_LEVEL);
    expect_still(&x,YZ_LEVEL,26);
    CHECK(measurement(&x)==YZ_VERIFY && !x.m.field.rear_observed);
    confirm(&x,YZ_VERIFY,YZ_DISABLING);
    CHECK(x.m.field.rear_observed && x.m.field.guide_observed);
    done(&x);
    trace_source=NULL;
}

static void keys(void)
{
    YzKeyboard k={0};
    uint32_t word=1u<<24|YK_STEP_200<<12;
    yz_keyboard_sample(&k,word,100,false);
    CHECK(k.rc.valid && !k.rc.enabled);
    yz_keyboard_sample(&k,(word+=1u<<24)|YK_ARM|YK_CONFIRM,104,false);
    CHECK(!k.rc.valid);
    yz_keyboard_sample(&k,(word+=1u<<24),108,false);
    yz_keyboard_sample(&k,(word+=1u<<24)|YK_ARM,112,false);
    yz_keyboard_sample(&k,(word+=1u<<24)|YK_ARM|YK_SPACE|YK_CONFIRM,116,false);
    CHECK(k.rc.valid && k.rc.keyboard && k.rc.confirm && k.rc.proceed);
    yz_keyboard_sample(&k,(word+=1u<<24)|YK_ARM|YK_SPACE|YK_CONFIRM,120,true);
    CHECK(!k.rc.valid);
    YzMotion m={.last_ms=UINT32_MAX-20};
    yz_motion_enter(&m,YZ_CONFIRM);
    YzRadio r={.stamp_ms=UINT32_MAX-10};
    CHECK(!yz_field_confirm(&m,&r,true) && m.field.confirm_armed);
    r.sd_transition=true;
    CHECK(!yz_field_confirm(&m,&r,true) && m.field.confirm_armed);
    r.sd_transition=false;
    r.proceed=true;
    r.stamp_ms=2;
    CHECK(yz_field_confirm(&m,&r,true));
    CHECK(!yz_field_confirm(&m,&r,true));
    r.proceed=false; r.stamp_ms++;
    CHECK(!yz_field_confirm(&m,&r,true) && m.field.confirm_armed);
    CHECK(!yz_field_confirm(&m,&r,false) && !m.field.confirm_armed);
    r.proceed=true; r.stamp_ms++;
    CHECK(!yz_field_confirm(&m,&r,true));
}

static void poisoned(Case x)
{
    x.r.enabled=false;
    CHECK(tick(&x)==YZ_DISABLING);
    YzPreview p=plan(&x);
    YzFieldLink l={0};
    x.fb.receipt=(YzReceipt){0};
    CHECK(yz_link_begin(&l,&x.m,&x.fb,&p,0));
    for (unsigned i=0;i<p.count;i++) {
        const unsigned t=(i+1)*50000;
        const YzFrame *req=yz_link_submit(&l,t);
        CHECK(req && !yz_link_arbitration(&l,5,t+1) && yz_link_tx_ok(&l,t+100));
        if (req->id==0x200) continue;
        YzFrame f=reply(req,false);
        if (!l.request.mask) {
            YzFrame bad=f;
            bad.data[0]^=1;
            CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&bad,x.m.last_ms,t+120)==YZ_REPLY);
        }
        CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&f,x.m.last_ms,t+140)==YZ_OK);
    }
    CHECK(l.rejected && l.phase==YZ_LINK_IDLE && !x.fb.receipt.mask);
    CHECK(tick(&x)==YZ_FAULT && x.m.reason==YZ_UNCONFIRMED);
    x.fb.fd_replies&=~8;
    CHECK(tick(&x)==YZ_FAULT && (x.m.field.missed_fd&8));
}

/* 2026-12-17 5 号失联试验。FC 的 TXOK 后 25260 us 收到 D5，
 * 后续 FD 仍回 D5，不能把电机没有转动当成失能。 */
static void fault_d5(Case x)
{
    const YzFrame d5={.bus=1,.dlc=8,.data={0xd5,0x6f,0x61,0x80,7,0xff,0x14,0x11}};
    for (int i=0;i<2;++i) {
        if (i) {
            x.r.enabled=false;
            CHECK(tick(&x)==YZ_DISABLING);
        }
        YzFieldLink link={0};
        YzPreview p=plan(&x);
        YzFeedback f=x.fb;
        CHECK(yz_link_begin(&link,&x.m,&f,&p,1));
        CHECK(yz_link_submit(&link,2)->id==0x200 && yz_link_tx_ok(&link,20000));
        CHECK(yz_link_submit(&link,20200)->id==5 && yz_link_tx_ok(&link,40000));
        CHECK(yz_link_reply(&link,&x.m.core,&f,&d5,x.m.last_ms,60700)==YZ_DM_FAULT);
        CHECK(link.rejected && !f.receipt.mask && f.dm_trip==0xd5 && !f.fd_replies);
        if (i) {
            x.fb=f;
            CHECK(tick(&x)==YZ_FAULT && !x.m.field.complete && !x.m.field.disabled);
            CHECK(yz_field_batch(&x.m)==YZ_BATCH_DISABLE && x.m.field.missed_fd==15);
        }
    }
}

static void assist(Case x)
{
    for (unsigned i=0;i<2;i++) {
        x.m.core.cfg.field.assist_limit_nm[i]=.25f;
        x.m.core.cfg.field.assist_rate_nmps[i]=5;
    }
    CHECK(yz_field_valid(&x.m));
    x.r.proceed=true;
    CHECK(measurement(&x)==YZ_PAIR_EXTEND);
    load(&x,true);
    x.m.core.out.leg_rad[0]+=.003f;
    x.m.core.out.leg_rad[1]-=.003f;
    CHECK(measurement(&x)==YZ_PAIR_EXTEND);
    const float a=x.m.core.out.leg_assist_nm[0];
    CHECK(a>0 && a<=.0201f && x.m.core.out.leg_assist_nm[1]<0);
    x.r.proceed=false;
    const float ref=x.m.core.out.leg_rad[0];
    CHECK(measurement(&x)==YZ_PAIR_EXTEND && x.m.paused);
    CHECK(fabsf(x.m.core.out.leg_rad[0]-ref)<1e-6f && a==x.m.core.out.leg_assist_nm[0]);
    YzFieldLink l={0};
    YzPreview p=plan(&x);
    CHECK(yz_link_begin(&l,&x.m,&x.fb,&p,0));
    p.frame[1].data[7]^=64;
    l=(YzFieldLink){0};
    CHECK(!yz_link_begin(&l,&x.m,&x.fb,&p,0));
    x.r.enabled=false;
    CHECK(tick(&x)==YZ_DISABLING && x.m.core.out.leg_assist_nm[0]==0);
}

static void snapshot(const char *file)
{
    FILE *out=fopen(file,"wbx");
    CHECK(out && fwrite((const void *)&yz_step_log,sizeof yz_step_log,1,out)==1);
    CHECK(!fclose(out));
}

static void logger(const char *file)
{
    Case x=start(YZ_PAIR_FREE);
    CHECK(tick(&x)==YZ_READY);
    x.r.enabled=true;
    CHECK(tick(&x)==YZ_PREFLIGHT);
    uint32_t t=UINT32_MAX-900;
    yz_record_tick(&x.m,&x.fb,t,0);
    CHECK(yz_step_log.magic==YZ_LOG_MAGIC && yz_step_log.state==YZ_RECORDING);
    const YzFrame req={.bus=1,.id=7};
    YzFrame f=reply(&req,false);
    yz_record_leg(&f,t+168000);
    f.data[0]=8;
    yz_record_leg(&f,t+336000);
    f.data[0]=6;
    yz_record_leg(&f,t+374000);
    CHECK(yz_step_log.frames==2 && yz_step_log.rx[0].us==1000);
    f.data[0]=7;
    yz_record_leg(&f,t+168*4200);
    CHECK(yz_step_log.gap_us[0]==3200);
    yz_motion_abort(&x.m,x.m.last_ms+8,YZ_REPLY);
    yz_record_tick(&x.m,&x.fb,t+168*8000,650);
    CHECK(yz_step_log.events==2 && yz_step_log.state==YZ_INTERRUPTED &&
          yz_step_log.reason==YZ_REPLY && yz_step_log.elapsed_us==8000);
    if (file) snapshot(file);
    yz_motion_enter(&x.m,YZ_PREFLIGHT);
    yz_record_tick(&x.m,&x.fb,t,0);
    CHECK(yz_step_log.serial==2 && yz_step_log.frames==0 && yz_step_log.events==1);
    for (unsigned i=0;i<=YZ_LEG_FRAMES;i++) yz_record_leg(&f,t+(i+1)*1680u);
    yz_record_tick(&x.m,&x.fb,t+16800000,700);
    CHECK(yz_step_log.frames==YZ_LEG_FRAMES+1 && yz_step_log.errors==2 &&
          yz_step_log.rx[0].us==(YZ_LEG_FRAMES+1)*10);
    yz_motion_abort(&x.m,x.m.last_ms+4,YZ_REPLY);
    yz_record_tick(&x.m,&x.fb,t+16800000+168,700);
    x=start(YZ_PAIR_FREE);
    CHECK(tick(&x)==YZ_READY);
    x.r.enabled=true;
    CHECK(tick(&x)==YZ_PREFLIGHT);
    yz_record_tick(&x.m,&x.fb,t,0);
    for (unsigned i=0;i<YZ_REG_ROUNDS;i++) {
        batch(&x,YZ_BATCH_REG);
        CHECK(tick(&x)==YZ_PREFLIGHT);
    }
    batch(&x,YZ_BATCH_OFF_POLL);
    x.fb.track[0].speed=-.05128205f;
    CHECK(tick(&x)==YZ_FAULT && !x.m.field.engaged && !plan(&x).count);
    yz_record_tick(&x.m,&x.fb,t+168*4000*(YZ_REG_ROUNDS+1),600);
    CHECK(yz_step_log.state==YZ_INTERRUPTED && yz_step_log.axis==5 &&
          yz_step_log.reason==YZ_POSE && !yz_step_log.errors);
}
/* Each pair of captured track replies is injected into the same independent
 * WAIT fixture. No leg or wheel dynamics, no playback of actuation commands. */
static void track_samples(const char *path)
{
    FILE *file=fopen(path,"rb");
    const unsigned char header[8]={0,16,0,0,0,0,0,0};
    unsigned char row[64];
    CHECK(file && fread(row,1,8,file)==8 && !memcmp(row,header,8));
    Case base[3]={running(YZ_PAIR_FREE),running(YZ_PAIR_LOAD),running(YZ_PAIR_UP_FIRST)};
    unsigned trips[3]={0};
    for (unsigned k=0;k<1024;k++) {
        CHECK(fread(row,1,sizeof row,file)==sizeof row);
        for (unsigned i=0;i<4;i++) CHECK(row[i*16+8]==5+i);
        for (unsigned j=0;j<3;j++) {
            Case x=base[j];
            unsigned cause=0;
            for (unsigned i=0;i<2;i++) {
                YzFrame f={.bus=1,.dlc=8,.id=0};
                memcpy(f.data,row+i*16+8,8);
                CHECK(yz_receive(&x.m.core,&x.fb,&f,x.m.last_ms));
                if (!k) base[j].m.field.pair_tracks[i]=x.m.field.pair_tracks[i]=x.fb.track[i].position_rad;
                const int v=(f.data[3]<<4)|(f.data[4]>>4);
                if (!cause && abs(2*v-4095)*600>=4095) cause=i+5;
            }
            if (cause) {
                CHECK(tick(&x)==YZ_FAULT && x.m.reason==YZ_POSE && x.m.lagged_dm==cause);
                CHECK(!x.m.core.out.active && yz_field_batch(&x.m)==YZ_BATCH_DISABLE);
                trips[j]++;
            } else CHECK(tick(&x)==YZ_PAIR_WAIT);
        }
    }
    CHECK(fgetc(file)==EOF && !ferror(file) && !fclose(file));
    printf("{\"samples\":1024,\"free_trips\":%u,\"load_trips\":%u,\"up_trips\":%u}\n",
           trips[0],trips[1],trips[2]);
}

/* Only the two direct FD replies come from the recorded bus. Replay at their
 * measured timestamps, then suppress or delay each reply independently. */
static void pair_stop_replay(const char *path)
{
    FILE *f=fopen(path,"rb");
    uint32_t log[2][91];
    CHECK(f && fread(log,1,sizeof log,f)==sizeof log && fgetc(f)==EOF && !fclose(f));
    Case base=running(YZ_PAIR_UP_FIRST);
    base.r.enabled=false;
    CHECK(tick(&base)==YZ_DISABLING);
    for (int fault=-1;fault<4;fault++) {
        Case x=base;
        YzPreview p=plan(&x);
        YzFieldLink l={0};
        x.fb.receipt=(YzReceipt){0};
        x.fb.fd_replies=0;
        CHECK(p.count==2 && yz_link_begin(&l,&x.m,&x.fb,&p,0));
        uint32_t ready=0;
        for (int j=0;j<2;j++) {
            const uint32_t *v=log[j];
            CHECK(v[0]==7u+j && v[1]==4 && v[2]==16 && v[3]==1 && v[4]==1 && !v[5]);
            CHECK(v[6]<v[7] && v[7]<v[8] && v[8]-v[6]<YZ_OFF_SLOT_US);
            const uint32_t start=v[6]<ready ? ready : v[6];
            const YzFrame *req=yz_link_submit(&l,start*YZ_CLOCK_MHZ);
            CHECK(req && req->id==v[0] && req->data[7]==0xfd);
            CHECK(yz_link_tx_ok(&l,(start+v[7]-v[6])*YZ_CLOCK_MHZ));
            YzFrame reply={.bus=1,.dlc=8};
            memcpy(reply.data,v+9,8);
            if (fault==j || fault==j+2) {
                ready=start+YZ_OFF_SLOT_US;
                if (fault==j+2)
                    CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&reply,x.m.last_ms,
                                        ready*YZ_CLOCK_MHZ)==YZ_REPLY);
                yz_link_progress_stop(&l,ready*YZ_CLOCK_MHZ);
            } else {
                ready=start+v[8]-v[6];
                CHECK(yz_link_reply(&l,&x.m.core,&x.fb,&reply,x.m.last_ms,
                                    ready*YZ_CLOCK_MHZ)==YZ_OK);
            }
        }
        CHECK(l.phase==YZ_LINK_IDLE && !x.m.core.out.active);
        if (fault<0) {
            CHECK(tick(&x)==YZ_DISABLING && x.m.field.disabled && !x.m.field.stopped);
        } else {
            CHECK(tick(&x)==YZ_FAULT && x.m.reason==YZ_UNCONFIRMED);
            CHECK(!x.m.field.disabled && !x.m.field.stopped && !x.m.core.out.active);
            CHECK(yz_field_batch(&x.m)==YZ_BATCH_DISABLE && plan(&x).frame[0].id==8);
        }
    }
    puts("FD replay: both received, each missing, each late");
}

int main(int argc,char **argv)
{
    if (argc==3 && !strcmp(argv[1],"--pair-stop")) {
        pair_stop_replay(argv[2]);
        return 0;
    }
    if (argc==3 && !strcmp(argv[1],"--four-axis-windows")) {
        four_axis_windows(argv[2]);
        return 0;
    }
    if (argc==3 && !strcmp(argv[1],"--interrupted")) {
        /* 固定反馈验证急停日志，注入许可撤销，不模拟机构响应。 */
        tracing=true;
        Case x=running(YZ_PAIR_FREE);
        trace_source=&x;
        x.r.proceed=true;
        CHECK(measurement(&x)==YZ_PAIR_EXTEND);
        x.r.enabled=false;
        x.fb.leg[0].speed=.1f;
        CHECK(measurement(&x)==YZ_DISABLING && !x.m.core.out.active);
        batch(&x,YZ_BATCH_DISABLE);
        CHECK(tick(&x)==YZ_DISABLING && x.m.field.disabled);
        for (unsigned i=0;i<17;i++) {
            batch(&x,YZ_BATCH_STOP_POLL);
            if (!i) {
                x.fb.leg[0].speed=.1f;
                x.fb.leg[0].position_rad+=6*25.f/65535;
            }
            CHECK(tick(&x)==(i==16 ? YZ_LOCKED : YZ_DISABLING));
        }
        CHECK(x.m.field.stopped && !x.m.field.complete && yz_step_log.state==YZ_INTERRUPTED);
        snapshot(argv[2]);
        return 0;
    }
    if (argc==3 && !strcmp(argv[1],"--tracks")) {
        track_samples(argv[2]);
        return 0;
    }
    if (argc==4 || argc==5) {
        tracing=true;
        for (YzFieldMode mode=YZ_PAIR_FREE;mode<=YZ_STEP_200;mode++) {
            Case x=running(mode);
            if (yz_pair(mode)) paired(x);
            else step(x);
            CHECK(yz_step_log.mode==(unsigned)mode && yz_step_log.state==YZ_CONTROL_DONE);
            snapshot(argv[mode]);
        }
        if (argc==5) {
            up_first(running(YZ_PAIR_UP_FIRST));
            CHECK(yz_step_log.mode==YZ_PAIR_UP_FIRST && yz_step_log.state==YZ_CONTROL_DONE);
            snapshot(argv[4]);
        }
        return 0;
    }
    CHECK(argc==1 || argc==2);
    logger(argc==2 ? argv[1] : NULL);
    keys();
    transactions();
    up_limits();
    for (YzFieldMode i=YZ_PAIR_FREE;i<=YZ_PAIR_UP_FIRST;i++) flat_lockout(i);
    Case up=running(YZ_PAIR_UP_FIRST);
    safety_limits(&up);
    interlocks(up);
    shutdown_tests(up);
    pair_cutoff(up);
    pair_stationary(&up);
    reverse_stroke(up);
    pair_progress(up);
    up_first(up);
    for (YzFieldMode mode=YZ_PAIR_FREE;mode<=YZ_STEP_200;mode++) {
        Case x=running(mode);
        safety_limits(&x);
        interlocks(x);
        shutdown_tests(x);
        poisoned(x);
        if (yz_pair(mode)) {
            pair_stationary(&x);
            reverse_stroke(x);
        }
        if (mode==YZ_PAIR_FREE) { pair_progress(x); pair_cutoff(x); }
        if (mode==YZ_STEP_200) track_pacing(x);
        if (mode==YZ_STEP_200) fault_d5(x);
        if (mode==YZ_PAIR_LOAD) assist(x);
        if (yz_pair(mode)) paired(x);
        else step(x);
    }
    printf("%u assertions, no hardware or plant\n",checks);
}
