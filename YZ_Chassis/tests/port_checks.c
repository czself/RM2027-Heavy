#include "board/yz_port.h"
#include "board/yz_profile.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VERIFY(x) do { if (!(x)) { fprintf(stderr, "port:%d %s\n", __LINE__, #x); exit(1); } } while (0)
static YzFrame captured;

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, CAN_TxHeaderTypeDef *h,
                                       const uint8_t *data, uint32_t *mailbox)
{
    VERIFY(h->IDE == CAN_ID_STD && h->RTR == CAN_RTR_DATA && h->DLC <= 8);
    captured = (YzFrame){.bus = can->bus, .id = h->StdId, .dlc = h->DLC};
    memcpy(captured.data, data, h->DLC);
    *mailbox = 1;
    return HAL_OK;
}

static void compare(const YzFrame *f)
{
    VERIFY(captured.bus == f->bus && captured.id == f->id && captured.dlc == f->dlc);
    VERIFY(memcmp(captured.data, f->data, f->dlc) == 0);
    captured = (YzFrame){0};
}

void port_checks(YzConfig cfg)
{
    YzCommand cmd = {0};
    VERIFY(!yz_board_input(&cmd));
    VERIFY(yz_board_submit(&(YzCommand){.groups = YZ_WHEELS, .stamp_ms = 10}));
    VERIFY(yz_board_submit(&(YzCommand){.stamp_ms = 11}));
    VERIFY(!yz_board_submit(&(YzCommand){.groups = YZ_ALL, .stamp_ms = 12}));
    VERIFY(yz_board_input(&cmd) && cmd.stamp_ms == 11 && !cmd.groups);
    VERIFY(yz_board_submit(&(YzCommand){.estop = true, .stamp_ms = 13}));
    VERIFY(!yz_board_submit(&(YzCommand){.stamp_ms = 14}));
    VERIFY(yz_board_input(&cmd) && cmd.estop && !yz_board_input(&cmd));

    CAN_HandleTypeDef a = {1}, b = {2};
    YzDevices dev;
    YzPreview view;
    YzChassis c;
    /* Deliberately scatter IDs across the two 3508 command groups. */
    const uint8_t ids[] = {7, 1, 8, 4};
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) cfg.wheel[i].id = ids[i];
    VERIFY(yz_init(&c, &cfg) == YZ_NEED_STOP);
    VERIFY(!yz_bind(&dev, &c.cfg, &a, &a));
    VERIFY(yz_bind(&dev, &c.cfg, &a, &b));
    VERIFY(!yz_preview(&view, &dev, &c) && view.count == 0);
    c.state = YZ_RUNNING;
    c.out = (YzOutput){.active = YZ_ALL, .current = {-1,0x1234,-16384,16384},
        .track_radps = {4.125f, -5.75f}, .leg_rad = {-0.77f, 0.91f}};
    VERIFY(yz_preview(&view, &dev, &c) && view.count == 6);
    const uint8_t hi[] = {0,0,0,0,0xff,0xff,0xc0,0};
    const uint8_t lo[] = {0x12,0x34,0,0,0,0,0x40,0};
    VERIFY(view.frame[0].id == 0x1ff && view.frame[1].id == 0x200);
    VERIFY(view.frame[0].bus == 1 && view.frame[1].bus == 1);
    VERIFY(!memcmp(view.frame[0].data, hi, 8) && !memcmp(view.frame[1].data, lo, 8));
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        VERIFY(DMJ4310_SendVelocity(&dev.track[i], c.out.track_radps[i]) == HAL_OK);
        compare(&view.frame[2 + 2 * i]);
        VERIFY(DMJ4340_SendPositionVelocity(&dev.leg[i], c.out.leg_rad[i],
                                            cfg.leg_rate_radps) == HAL_OK);
        compare(&view.frame[3 + 2 * i]);
    }
    c.state = YZ_ESTOP;
    VERIFY(!yz_preview(&view, &dev, &c) && view.count == 0);
    puts("C620 group packing and DM driver payloads verified (host HAL capture)");
}
