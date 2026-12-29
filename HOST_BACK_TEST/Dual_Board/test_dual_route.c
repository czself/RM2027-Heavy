#include "../Host_Trace/HostTrace.h"
#include "Mc02CanProtocol.h"
#include <stdio.h>
#include <string.h>
static int fails = 0;
#define CHECK(c) HOST_CHECK(c, fails)  /*!< 检查一次并累计失败，保留后续诊断。 */
/**
 * @brief 按当前编译角色验证各端口应接受或拒绝的帧，累计失败数作为退出依据。
 */
int main(void)
{
    uint8_t mit[8] = {1}, rd[8] = {0}, fb[8] = {0}, link[8] = {0};
    rd[0] = 1; rd[2] = 0x33; rd[3] = 8;
    link[0] = 1; link[1] = 0x11;
#if MC02_BOARD_ROLE == 1
    HOST_STEP("板1总线路由");
    /* 板1：CAN1 仅四轮；CAN2 达妙；CAN3 仅收0x311/发0x310 */
    CHECK(Mc02Can_CheckRx(1, 0x201, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(1, 0x204, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(1, 0x205, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(1, 0x200, 8, fb) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(1, 0x1FF, 8, fb) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(2, 0x000, 8, mit, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(2, 1, 8, mit) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, rd) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x201, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x311, 8, link, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(3, 0x310, 8, link, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 0x310, 8, link) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 0x311, 8, link) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x000, 8, mit, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 1, 8, mit) == MC02_CAN_REJECT_ID);
#else
    HOST_STEP("板2总线路由");
    /* 板2：CAN1 仅摩擦轮 左ID1=0x201/右ID2=0x202，TX 0x200（旧0x205/206、0x1FF拒绝）；CAN2 上装；CAN3 链路 */
    CHECK(Mc02Can_CheckRx(1, 0x201, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(1, 0x202, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(1, 0x203, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(1, 0x205, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(1, 0x206, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(1, 0x200, 8, fb) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(1, 0x1FF, 8, fb) == MC02_CAN_REJECT_ID);
    HOST_STEP("跨总线相同标识符隔离");
    /* 跨总线同ID隔离：0x201/0x202 在板2 CAN1与CAN2均合法；CAN2 上装同号仍正常 */
    CHECK(Mc02Can_CheckRx(2, 0x201, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x202, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x203, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_Can1FrictionSlot(0x201) == 0 && Mc02Can_Can1FrictionSlot(0x202) == 1 && Mc02Can_Can1FrictionSlot(0x205) == -1);
    HOST_STEP("板2帧编码");
    /* 新板2 CAN1 组帧：0x200 槽1=左摩擦轮、槽2=右摩擦轮、槽3/4=0 */
    {
        const int16_t fr[2] = {100, -200};
        uint8_t g[8] = {0};
        Mc02Can_BuildCan1FrictionFrames(fr, g);
        const int16_t l = (int16_t)(((uint16_t)g[0] << 8) | g[1]);
        const int16_t r = (int16_t)(((uint16_t)g[2] << 8) | g[3]);
        const int16_t s3 = (int16_t)(((uint16_t)g[4] << 8) | g[5]);
        const int16_t s4 = (int16_t)(((uint16_t)g[6] << 8) | g[7]);
        CHECK(l == 100 && r == -200 && s3 == 0 && s4 == 0);
    }
    CHECK(Mc02Can_CheckRx(2, 0x201, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x203, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x205, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x208, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(2, 0x200, 8, fb) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, fb) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x207, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(2, 1, 8, mit) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x310, 8, link, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(3, 0x311, 8, link, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 0x311, 8, link) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 0x310, 8, link) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x310, 7, link, true) == MC02_CAN_REJECT_DLC);
    CHECK(Mc02Can_CheckRx(3, 0x000, 8, mit, true) == MC02_CAN_REJECT_ID);
#endif
    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok dual route role%d\n", MC02_BOARD_ROLE); return 0;
}
