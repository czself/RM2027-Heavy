/* 前台键鼠工具的离线入口。通过真实控制器和总线帧驱动虚拟电机。 */
#include "yz_keyboard.h"
#include "yz_plant.h"
#include "board/drive/yz_settings.h"
#include <math.h>

static YzSim sim;
static YzKeyboard keyboard;

int yz_keys_init(unsigned profile)
{
    if (!yz_keyboard_profile_valid(profile)) return 0;
    if (profile == YK_DRIVE) {
        YzConfig cfg;
        YzTuning tune;
        if (!yz_sim_init(&sim, YZ_WHEELS, 0) || !yz_drive_profile(&cfg, &tune) ||
            !cfg.wheel_current_only || !yz_motion_init(&sim.motion, &cfg, &tune) ||
            !yz_bind(&sim.devices, &cfg, &sim.bus[0], &sim.bus[1])) return 0;
    } else if (!yz_sim_cascade(&sim, YZ_ALL, profile == YK_STEP_200 ? .200f : 0)) return 0;
    sim.mute_radio = true;
    keyboard = (YzKeyboard){0};
    return 1;
}

uint32_t yz_keys_tick(uint32_t word, float values[8])
{
    yz_keyboard_sample(&keyboard, word, sim.now + YZ_TICK_MS, sim.motion.core.cfg.wheel_current_only);
    sim.radio = keyboard.rc;
    if (!yz_sim_tick(&sim)) return UINT32_MAX;
    const YzPlant *p = &sim.plant;
    values[0] = p->x;
    values[1] = p->y;
    values[2] = p->yaw;
    values[3] = p->q[0];
    values[4] = p->q[1];
    values[5] = yz_sim_support(p);
    values[6] = p->guide_supported && p->rolled && p->crossed && p->rear_x > .05f &&
                fabsf(p->rear_z - .200f) < .001f;
    values[7] = sim.motion.core.out.active;
    return yz_keyboard_status(&keyboard, &sim.motion);
}
