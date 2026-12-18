#ifndef YZ_LEG_PAIR_H
#define YZ_LEG_PAIR_H
#include "track_pair.h" /* Shared SRAM transaction format only. */

/* Supported rear legs, one upward pulse. No extension, holding or retry. */
enum { LP_PERIOD=3000, LP_DIFF=4, LP_CAP=512, LP_LEFT=35257 };
#if defined(YZ_LEG_SOFT_LEFT)
#ifndef YZ_LEG_EARLY_CUT
#error "Reduced start torque requires the early-cut stand profile"
#endif
enum { LP_DURATION=54000, LP_TRAVEL=32, LP_RIGHT=28785, LP_LEFT_FORCE=1872 };
#elif defined(YZ_LEG_TRIM_LEFT)
#ifndef YZ_LEG_UP_32
#error "Left reduction requires the 32-code stand profile"
#endif
#ifdef YZ_LEG_LEAD_CUT
#ifdef YZ_LEG_EARLY_CUT
enum { LP_DURATION=54000, LP_TRAVEL=32, LP_RIGHT=28785, LP_LEFT_FORCE=1856 };
#else
enum { LP_DURATION=54000, LP_TRAVEL=32, LP_RIGHT=28782, LP_LEFT_FORCE=1856 };
#endif
#else
enum { LP_DURATION=54000, LP_TRAVEL=32, LP_RIGHT=28761, LP_LEFT_FORCE=1856 };
#endif
#elif defined(YZ_LEG_UP_32)
/* Separate image tied to the position recorded after the 8-code pulse. */
enum { LP_DURATION=54000, LP_TRAVEL=32, LP_RIGHT=28759, LP_LEFT_FORCE=1829 };
#else
enum { LP_DURATION=27000, LP_TRAVEL=8, LP_RIGHT=28754, LP_LEFT_FORCE=1829 };
#endif
_Static_assert(LP_CAP>48+4*(LP_DURATION/LP_PERIOD)+6+2*167+4,
               "must reserve both stop commands and all confirmation polls");
enum { LP_PREFLIGHT=1, LP_READY, LP_SETUP, LP_BUS, LP_FEEDBACK, LP_TRIP,
       LP_REVERSE, LP_SKEW, LP_TIME, LP_FIRST_LIMIT };
typedef struct {
    uint32_t magic,count,reason,origin[2],changed,attempted,disabled,
             still,restored,start,stop,peak_diff,moves[2],cleanup_fault;
    TrackEvent events[LP_CAP];
} LegPairLog;
_Static_assert(sizeof(LegPairLog)==20544,"leg pair log");
typedef struct {
    uint32_t (*now)(void);
    bool (*service)(void);
    bool (*send)(const TrackRequest *,volatile TrackEvent *);
    volatile LegPairLog *log;
} LegPairIO;

bool lp_frame(const TrackRequest *req,unsigned *addr,unsigned *dlc);
#if defined(YZ_LEG_EARLY_CUT) && !defined(YZ_LEG_LEAD_CUT)
#error "early reduction needs lead cut"
#endif
#ifdef YZ_LEG_LEAD_CUT
#ifndef YZ_LEG_TRIM_LEFT
#error "lead cut requires the reduced left torque profile"
#endif
unsigned lp_leader(int difference,int speed_difference,unsigned offset);
#endif
void lp_run(LegPairIO *io,const unsigned origin[2],bool powered);
#endif
