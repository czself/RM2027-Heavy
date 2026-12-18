#ifndef YZ_TRIAL_PREFLIGHT_H
#define YZ_TRIAL_PREFLIGHT_H
#include "stm32f407xx.h"
#include "dm_probe.h"

#if !defined(DM_POSE) || defined(DM_ALLOW_ID) || DM_SCAN_BUS != 1
#error "Only for the CAN1 bench"
#endif
/* 本车 4 个达妙和 4 路 C620，检测失联、溢出与非预期地址。 */
static bool clean(uint32_t wheel_epoch)
{
    const volatile DmJoint *j=&report.joint;
    if (report.errors || report.tx_fail[0] || j->txerr || j->other || j->timeout ||
        j->overflow || j->invalid || j->non_wheel || CAN1->ESR ||
        (CAN1->RF0R & CAN_RF0R_FOVR0) || !(CAN1->MCR & CAN_MCR_NART)) return false;
    for (unsigned i=0;i<4;i++)
        if (j->wheel[i].count<500 || j->wheel[i].peak>36 || j->wheel[i].gap>3000 ||
            (DWT->CYCCNT-wheel_epoch)/84u-j->wheel[i].last>3000 || j->wheel[i+4].count)
            return false;
    return true;
}

static unsigned code(uint32_t lo) { return ((lo>>8)&255)*256+((lo>>16)&255); }
static unsigned speed(uint32_t lo,uint32_t hi) { return (lo>>24)*16+((hi>>4)&15); }
static bool disabled(unsigned i,uint32_t lo,uint32_t hi)
{
    const unsigned v=speed(lo,hi), tol=i<2 ? 3 : 10;
    return (lo&255)==i+5 && v>=2048-tol && v<=2047+tol;
}

/* 仅失能检查和无动力双腿采样。5 号静止时实测跨相邻两个位置码。
 * 固定整个窗口的极差，不能用相邻差来容许累积漂移。SRAM 启动无 BSS 清零。 */
static inline bool same_position(unsigned i, uint32_t lo, bool first)
{
#if defined(YZ_DM_STOP_PROBE) || defined(YZ_DM_TRACK_BENCH) || defined(YZ_DM_LEG_BENCH) || (defined(YZ_DM_CAPTURE) && YZ_DM_CAPTURE == 0)
    if (i==0) {
        static unsigned low,high;
        const unsigned p=code(lo);
        if (first) low=high=p;
        if (p<low) low=p;
        if (p>high) high=p;
        return high-low<=1;
    }
#else
    (void)first;
#endif
    return code(lo)==code(report.poses[0][i].lo);
}

static inline bool inventory(uint32_t wheel_epoch)
{
    /* 50 次识别、4 次 RID 9、16 轮各 12 次查询，空地址占 22 次。 */
    if (!clean(wheel_epoch) || report.phase!=2 || report.result!=SCANNED || report.total!=4 ||
        report.timeout_valid!=15 || report.sent[0]!=246 || report.rx[0]!=224) return false;
    for (unsigned i=0;i<4;i++) {
        const volatile DmFound *f=&report.found[i];
        if (f->bus!=1 || f->id!=5+i || f->master || f->valid!=3 || f->mode!=1 ||
            f->version!=0x30323037 || f->pmax!=0x41480000 ||
            f->vmax!=(i<2?0x41f00000:0x41200000) ||
            f->tmax!=(i<2?0x41200000:0x41e00000)) return false;
        for (unsigned n=0;n<DM_ROUNDS;n++) {
            const volatile DmPose *p=&report.poses[n][i];
            if (p->valid!=7 || !disabled(i,p->lo,p->hi) ||
                !same_position(i,p->lo,n==0)) return false;
        }
    }
    return true;
}

#endif
