#include "../Host_Trace/HostTrace.h"
#include "Two_Board.h"
#include <stdio.h>
#include <string.h>
static int fails = 0;
#define CHECK(c) HOST_CHECK(c, fails)  /*!< 检查一次并累计失败，保留后续诊断。 */
static uint32_t T;
/**
 * @brief 模拟一次生成帧和成功发送，可保存帧副本或跳过对端接收，以构造单向丢包测试。
 */
static int send_to(Link *txl, Link *rxl, uint16_t *oid, uint8_t od[8], uint32_t t)
{
    uint16_t id; uint8_t d[8];
    if (!link_poll_tx(txl, t, &id, d)) return -2;
    link_commit_tx(txl, d[2], t);
    if (oid) *oid = id; if (od) memcpy(od, d, 8);
    if (!rxl) return 0;
    return link_rx(rxl, id, d, 8, t, t);
}
/**
 * @brief 在两份实例间交替交换四帧，每一步推进模拟微秒时钟，建立后续测试的初始会话。
 */
static void handshake(Link *b1, Link *b2, uint32_t *t)
{
    *t += LINK_PERIOD_US; send_to(b1, b2, NULL, NULL, *t);
    *t += LINK_PERIOD_US; send_to(b2, b1, NULL, NULL, *t);
    *t += LINK_PERIOD_US; send_to(b1, b2, NULL, NULL, *t);
    *t += LINK_PERIOD_US; send_to(b2, b1, NULL, NULL, *t);
}
/**
 * @brief 用两份独立协议实例模拟双向收发，检查重复帧、重启、回显与超时边界。
 */
int main(void)
{
    Link b1, b2; uint16_t id; uint8_t d[8]; T = 1000000u;
    link_init(&b1, BOARD1, T); link_init(&b2, BOARD2, T);
    HOST_STEP("双板握手与状态查询");
    /* 基本 handshake 与许可 */
    handshake(&b1, &b2, &T);
    CHECK(b1.peer_online && b1.session_valid && b1.echo_ok && b2.session_valid);
    CHECK(b1.rx_fault == 0 && link_can_act(&b1, REQ_STATUS, ST_ONLINE));
    HOST_STEP("状态故障与请求确认");
    /* Case 5a: 状态故障帧可诊断但否决动作; 正常请求确认流程 */
    link_set_board2_local(&b2, ST_FRICTION_VALID|ST_UPPER_VALID|ST_DIAL_READY, 0, 0);
    link_set_board1_request(&b1, REQ_DIAL_PERMIT);
    CHECK(!b1.req_confirmed);
    T += LINK_PERIOD_US; send_to(&b1, &b2, NULL, NULL, T);
    T += LINK_PERIOD_US; send_to(&b2, &b1, NULL, NULL, T);
    CHECK(link_can_act(&b1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    /* 取消后立即重新请求：必须等新的状态确认 */
    link_set_board1_request(&b1, 0);
    link_set_board1_request(&b1, REQ_DIAL_PERMIT);
    CHECK(!b1.req_confirmed && !link_can_act(&b1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    T += LINK_PERIOD_US; send_to(&b1, &b2, NULL, NULL, T);
    CHECK(!link_can_act(&b1, REQ_DIAL_PERMIT, ST_DIAL_READY)); /* 未收到新确认状态 */
    T += LINK_PERIOD_US; send_to(&b2, &b1, NULL, NULL, T);
    CHECK(b1.req_confirmed && link_can_act(&b1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    /* 故障状态: flags=0x1F fault7 可接收但否决动作 */
    uint8_t fb[8];
    link_poll_tx(&b2, T + LINK_PERIOD_US, &id, fb); /* not committed, craft */
    link_commit_tx(&b2, fb[2], T + LINK_PERIOD_US);
    fb[3] = ST_FLAGS_ALL; fb[4] = 7; fb[7] = link_crc8(fb);
    T += LINK_PERIOD_US;
    CHECK(link_rx(&b1, id, fb, 8, T, T) == 1);
    CHECK(!link_can_act(&b1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    /* 恢复无故障状态前板2 local fault 会清准备位并上报故障 */
    link_set_board2_local(&b2, ST_FRICTION_VALID|ST_UPPER_VALID|ST_DIAL_READY, 5, 0);
    T += LINK_PERIOD_US; send_to(&b2, &b1, &id, d, T);
    CHECK((d[3] & (ST_FRICTION_VALID|ST_UPPER_VALID|ST_DIAL_READY)) == 0u);
    CHECK((d[3] & ST_LOCAL_FAULT) && d[4] == 5);
    link_set_board2_local(&b2, ST_FRICTION_VALID|ST_UPPER_VALID|ST_DIAL_READY, 0, 0);

    HOST_STEP("固定回显与超时");
    /* Case 3: 固定回显不续双向期限 */
    Link c1, c2; uint32_t U = 2000000u;
    link_init(&c1, BOARD1, U); link_init(&c2, BOARD2, U);
    handshake(&c1, &c2, &U);
    CHECK(c1.session_valid);
    /* c2 keeps sending new seq but echo stays at c1's last tx seq: simulate c1->c2 interrupted */
    uint32_t last_recv_echo = c1.rx_echo;
    int stopped_tx = 1;
    for (int i = 0; i < 7; ++i) {
        U += LINK_PERIOD_US;
        if (!stopped_tx) send_to(&c1, &c2, NULL, NULL, U);
        uint8_t sd[8]; memcpy(sd, d, 8);
        (void)id;
        /* craft c2 status with frozen echo via poll/commit but override echo to old */
        uint16_t sid; uint8_t st[8];
        if (link_poll_tx(&c2, U, &sid, st)) {
            link_commit_tx(&c2, st[2], U);
            st[6] = last_recv_echo; st[7] = link_crc8(st);
            link_rx(&c1, sid, st, 8, U, U);
        }
        link_tick(&c1, U);
    }
    CHECK(!c1.session_valid && !link_can_act(&c1, REQ_STATUS, ST_ONLINE));

    HOST_STEP("断线恢复与拒绝旧帧");
    /* Case 1/2: 超时恢复与旧 echo 不建立会话 */
    Link e1, e2; uint32_t V = 3000000u;
    link_init(&e1, BOARD1, V); link_init(&e2, BOARD2, V);
    handshake(&e1, &e2, &V);
    CHECK(e1.session_valid && e2.session_valid);
    /* 让 e1 rx 超时，记录 timeout seq */
    for (int i = 0; i < 5; ++i) V += LINK_PERIOD_US;
    link_tick(&e1, V);
    CHECK(!e1.peer_online && e1.resync_pending && e1.rx_timeout_seq != 0);
    /* e2 继发 seq+1，echo 是超时前 e1 最后发过的 seq（旧 echo） */
    V += LINK_PERIOD_US;
    uint16_t sid; uint8_t st[8];
    CHECK(send_to(&e2, &e1, &sid, st, V) == 1);
    CHECK(e1.peer_online && !e1.session_valid && !e1.resync_pending); /* 续接在线但无会话 */
    /* e1 发新请求，e2 回状态确认新发送 -> 会话建立 */
    V += LINK_PERIOD_US; CHECK(send_to(&e1, &e2, NULL, NULL, V) == 1);
    V += LINK_PERIOD_US; CHECK(send_to(&e2, &e1, NULL, NULL, V) == 1);
    CHECK(e1.session_valid && e1.echo_ok);
    /* 超时后的延迟旧帧（到达时标早于超时）不能恢复 */
    Link r1, r2; uint32_t W = 4000000u;
    link_init(&r1, BOARD1, W); link_init(&r2, BOARD2, W);
    handshake(&r1, &r2, &W);
    uint8_t old[8]; uint16_t oid; uint8_t od[8];
    W += LINK_PERIOD_US; link_poll_tx(&r2, W, &oid, od); link_commit_tx(&r2, od[2], W);
    memcpy(old, od, 8); uint32_t old_t = W;
    for (int i = 0; i < 5; ++i) W += LINK_PERIOD_US;
    link_tick(&r1, W);
    CHECK(!r1.peer_online && r1.resync_pending);
    CHECK(link_rx(&r1, oid, old, 8, old_t, W + 1000u) == -1);
    CHECK(!r1.peer_online && r1.resync_pending && r1.rx_timeout_seq != 0); /* 失败不改恢复状态 */

    HOST_STEP("对端重启");
    /* Case 4: 对端重启 seq10->1 立即撤销旧许可并清动作请求 */
    Link p1, p2; uint32_t X = 5000000u;
    link_init(&p1, BOARD1, X); link_init(&p2, BOARD2, X);
    handshake(&p1, &p2, &X);
    link_set_board2_local(&p2, ST_FRICTION_VALID|ST_UPPER_VALID|ST_DIAL_READY,0,0);
    link_set_board1_request(&p1, REQ_DIAL_PERMIT);
    X += LINK_PERIOD_US; send_to(&p1, &p2, NULL,NULL,X);
    X += LINK_PERIOD_US; send_to(&p2, &p1, NULL,NULL,X);
    CHECK(link_can_act(&p1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    /* 构造 p2 重启新会话 seq=1 状态帧（echo=旧p1 seq） */
    uint8_t reboot[8]; link_encode(BOARD2, 1, ST_ONLINE, 0, 0, p1.tx_last_seq, reboot);
    X += 1000u;
    int rv = link_rx(&p1, LINK_ID_B2_TO_B1, reboot, 8, X, X);
    CHECK(rv == -1);
    CHECK(!p1.peer_online && p1.resync_pending); /* 立即撤销 */
    CHECK((p1.req_flags & REQ_DIAL_PERMIT) == 0u && (p1.req_flags & REQ_STATUS) != 0u);
    CHECK(!link_can_act(&p1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    /* 重启后新帧 echo=0 也不能建立会话或恢复旧请求 */
    uint8_t reboot0[8]; link_encode(BOARD2, 1, ST_ONLINE, 0, 0, 0, reboot0);
    CHECK(link_rx(&p1, LINK_ID_B2_TO_B1, reboot0, 8, p1.resync_since_us, p1.resync_since_us) == -1);
    CHECK(!p1.session_valid && (p1.req_flags & REQ_DIAL_PERMIT) == 0u);

    HOST_STEP("序号回绕");
    /* Case 6: 255->1 回绕及双方各 >255 次发送 */
    Link w1, w2; uint32_t Y = 6000000u;
    link_init(&w1, BOARD1, Y); link_init(&w2, BOARD2, Y);
    for (int i = 0; i < 280; ++i) {
        Y += LINK_PERIOD_US;
        CHECK(send_to(&w1, &w2, &id, d, Y) >= 0);
        Y += LINK_PERIOD_US;
        CHECK(send_to(&w2, &w1, &id, d, Y) >= 0);
    }
    CHECK(w1.peer_online && w2.peer_online && w1.session_valid && w2.session_valid);
    CHECK(w1.tx_frames > 255u && w2.tx_frames > 255u);
    /* 255->1 单步距离：构造直接 rx，历史需 simulate last=255 then seq1 */
    Link z1, z2; uint32_t Z = 7000000u;
    link_init(&z1, BOARD1, Z); link_init(&z2, BOARD2, Z);
    /* drive z2 sequence to 255 */
    uint8_t st2[8];
    for (int i = 0; i < 255; ++i) {
        Z += LINK_PERIOD_US;
        link_poll_tx(&z2, Z, &id, st2); link_commit_tx(&z2, st2[2], Z);
        if (i > 0) { /* echo can be 0; online accepts; avoid time jump */
            st2[7] = link_crc8(st2);
            int rr = link_rx(&z1, id, st2, 8, Z, Z);
            CHECK(rr >= 0);
        }
    }
    CHECK(z2.tx_last_seq == 255u);
    Z += LINK_PERIOD_US;
    link_poll_tx(&z2, Z, &id, st2); CHECK(st2[2] == 1u); link_commit_tx(&z2, st2[2], Z);
    CHECK(link_rx(&z1, id, st2, 8, Z, Z) == 1); /* 255->1 必须接受 */
    HOST_STEP("双向丢帧与重同步");
    /* --- CODEX-029C #1: 双向丢 100 周期后通过 startup 声明重同步 --- */
    Link d1, d2; uint32_t D = 8000000u;
    link_init(&d1, BOARD1, D); link_init(&d2, BOARD2, D);
    handshake(&d1, &d2, &D);
    CHECK(d1.session_valid && d2.session_valid);
    for (int i = 0; i < 10; ++i) {
        D += LINK_PERIOD_US; CHECK(send_to(&d1, &d2, NULL, NULL, D) >= 0);
        D += LINK_PERIOD_US; CHECK(send_to(&d2, &d1, NULL, NULL, D) >= 0);
    }
    /* 双向丢弃 100 周期：本地仍提交发送并 tick，发送帧带 startup 标志 */
    for (int i = 0; i < 200; ++i) {
        D += LINK_PERIOD_US;
        uint16_t xid; uint8_t xd[8];
        Link *tx = (i % 2 == 0) ? &d1 : &d2;
        if (link_poll_tx(tx, D, &xid, xd)) {
            CHECK((xd[5] & 0x80u) != 0u || tx->session_valid);
            link_commit_tx(tx, xd[2], D);
        }
        link_tick(&d1, D); link_tick(&d2, D);
    }
    CHECK(!d1.peer_online && !d2.peer_online && d1.resync_pending && d2.resync_pending);
    /* 恢复双向通信，最多40周期内应重建会话；旧请求许可不得自动恢复 */
    int recov = 0;
    for (int i = 0; i < 80 && recov == 0; ++i) {
        D += LINK_PERIOD_US;
        if (i % 2 == 0) send_to(&d1, &d2, NULL, NULL, D);
        else send_to(&d2, &d1, NULL, NULL, D);
        link_tick(&d1, D); link_tick(&d2, D);
        if (d1.peer_online && d2.peer_online && d1.session_valid && d2.session_valid) recov = 1;
    }
    CHECK(recov == 1);
    CHECK((d1.req_flags & REQ_DIAL_PERMIT) == 0u);

    HOST_STEP("重启后的握手");
    /* --- #2: 对端重启由 startup 标志立即撤销旧许可（即使序号跳变不显著） --- */
    Link q1, q2; uint32_t Q = 9000000u;
    link_init(&q1, BOARD1, Q); link_init(&q2, BOARD2, Q);
    handshake(&q1, &q2, &Q);
    link_set_board2_local(&q2, ST_FRICTION_VALID|ST_UPPER_VALID|ST_DIAL_READY, 0, 0);
    link_set_board1_request(&q1, REQ_DIAL_PERMIT);
    Q += LINK_PERIOD_US; send_to(&q1, &q2, NULL, NULL, Q);
    Q += LINK_PERIOD_US; send_to(&q2, &q1, NULL, NULL, Q);
    CHECK(link_can_act(&q1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    /* 板2重启（startup=1, seq=1），先收到板1旧请求也无妨 */
    Link q2r; link_init(&q2r, BOARD2, Q);
    link_set_board2_local(&q2r, ST_FRICTION_VALID|ST_UPPER_VALID|ST_DIAL_READY, 0, 0);
    Q += LINK_PERIOD_US;
    uint16_t rid; uint8_t rd[8];
    CHECK(link_poll_tx(&q2r, Q, &rid, rd));
    CHECK((rd[5] & 0x80u) != 0u);
    link_commit_tx(&q2r, rd[2], Q);
    CHECK(link_rx(&q1, rid, rd, 8, Q, Q) == 1);
    CHECK(!link_can_act(&q1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    CHECK((q1.req_flags & REQ_DIAL_PERMIT) == 0u && !q1.req_confirmed);
    /* 双向 new startup handshake 恢复在线，但准备位不会自动恢复旧许可 */
    int rec2 = 0;
    for (int i = 0; i < 60 && rec2 == 0; ++i) {
        Q += LINK_PERIOD_US;
        if (i % 2 == 0) send_to(&q2r, &q1, NULL, NULL, Q);
        else send_to(&q1, &q2r, NULL, NULL, Q);
        link_tick(&q1, Q); link_tick(&q2r, Q);
        if (q1.session_valid && q2r.session_valid) rec2 = 1;
    }
    CHECK(rec2 == 1);
    CHECK(!link_can_act(&q1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    CHECK((q1.req_flags & REQ_DIAL_PERMIT) == 0u);

    HOST_STEP("故障与准备位丢失");
    /* --- #3: 故障 / 已确认准备位丢失撤销旧动作请求和确认 --- */
    Link f1, f2; uint32_t F = 10000000u;
    link_init(&f1, BOARD1, F); link_init(&f2, BOARD2, F);
    handshake(&f1, &f2, &F);
    link_set_board2_local(&f2, ST_FRICTION_VALID|ST_UPPER_VALID|ST_DIAL_READY, 0, 0);
    link_set_board1_request(&f1, REQ_DIAL_PERMIT);
    F += LINK_PERIOD_US; send_to(&f1, &f2, NULL, NULL, F);
    F += LINK_PERIOD_US; send_to(&f2, &f1, NULL, NULL, F);
    CHECK(link_can_act(&f1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    /* 板2故障7上报 */
    link_set_board2_local(&f2, ST_FRICTION_VALID|ST_UPPER_VALID|ST_DIAL_READY, 7, 0);
    F += LINK_PERIOD_US; send_to(&f2, &f1, &rid, rd, F);
    CHECK(!link_can_act(&f1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    CHECK((f1.req_flags & REQ_DIAL_PERMIT) == 0u && !f1.req_confirmed);
    /* 板2恢复准备，无新操作请求不能恢复许可 */
    link_set_board2_local(&f2, ST_FRICTION_VALID|ST_UPPER_VALID|ST_DIAL_READY, 0, 0);
    for (int i = 0; i < 4; ++i) {
        F += LINK_PERIOD_US;
        if (i % 2 == 0) send_to(&f2, &f1, NULL, NULL, F);
        else send_to(&f1, &f2, NULL, NULL, F);
    }
    CHECK(!link_can_act(&f1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    /* 重新请求并得到新确认后才恢复 */
    link_set_board1_request(&f1, REQ_DIAL_PERMIT);
    F += LINK_PERIOD_US; send_to(&f1, &f2, NULL, NULL, F);
    CHECK(!link_can_act(&f1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    F += LINK_PERIOD_US; send_to(&f2, &f1, NULL, NULL, F);
    CHECK(link_can_act(&f1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    /* 准备位单独丢失（无故障）同样撤销旧请求 */
    link_set_board2_local(&f2, ST_FRICTION_VALID|ST_UPPER_VALID, 0, 0); /* 丢 DIAL_READY */
    F += LINK_PERIOD_US; send_to(&f2, &f1, NULL, NULL, F);
    CHECK(!link_can_act(&f1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    CHECK((f1.req_flags & REQ_DIAL_PERMIT) == 0u && !f1.req_confirmed);
    link_set_board2_local(&f2, ST_FRICTION_VALID|ST_UPPER_VALID|ST_DIAL_READY, 0, 0);
    for (int i = 0; i < 4; ++i) {
        F += LINK_PERIOD_US;
        if (i % 2 == 0) send_to(&f2, &f1, NULL, NULL, F);
        else send_to(&f1, &f2, NULL, NULL, F);
    }
    CHECK(!link_can_act(&f1, REQ_DIAL_PERMIT, ST_DIAL_READY));

    HOST_STEP("发送失败与序号复用");
    /* --- #4: 未实际成功完成的发送不进入回显历史；abort可重用序号 --- */
    Link g; uint32_t G = 11000000u;
    link_init(&g, BOARD1, G);
    G += LINK_PERIOD_US;
    CHECK(link_poll_tx(&g, G, &id, d) && d[2] == 1u);
    CHECK(g.tx_frames == 0u); /* poll未提交 */
    link_abort_tx(&g);
    CHECK(g.tx_pending_seq == 0u && g.tx_frames == 0u && g.tx_next_seq == 1u);
    G += LINK_PERIOD_US;
    CHECK(link_poll_tx(&g, G, &id, d) && d[2] == 1u); /* 失败后可复用序号 */
    link_commit_tx(&g, d[2], G);
    CHECK(g.tx_frames == 1u && g.tx_last_seq == 1u);

    HOST_STEP("查询帧与新请求分离");
    /* --- #5: 新请求开始前已生成的查询帧不能作为请求起点 --- */
    Link h1, h2; uint32_t H = 12000000u;
    link_init(&h1, BOARD1, H); link_init(&h2, BOARD2, H);
    handshake(&h1, &h2, &H);
    link_set_board2_local(&h2, ST_FRICTION_VALID | ST_UPPER_VALID | ST_DIAL_READY, 0, 0);
    H += LINK_PERIOD_US;
    CHECK(link_poll_tx(&h1, H, &id, d));
    CHECK((d[3] & REQ_DIAL_PERMIT) == 0u);
    link_set_board1_request(&h1, REQ_DIAL_PERMIT);
    link_commit_tx(&h1, d[2], H); /* 提交的是请求变更前生成的查询帧 */
    CHECK(h1.req_dirty && h1.req_min_tx_us == 0u && !h1.req_confirmed);
    CHECK(link_rx(&h2, id, d, 8, H, H) == 1);
    H += LINK_PERIOD_US;
    CHECK(link_poll_tx(&h2, H, &id, d));
    link_commit_tx(&h2, d[2], H);
    CHECK(link_rx(&h1, id, d, 8, H, H) == 1);
    CHECK(!h1.req_confirmed && !link_can_act(&h1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    H += LINK_PERIOD_US;
    CHECK(link_poll_tx(&h1, H, &id, d));
    CHECK((d[3] & REQ_DIAL_PERMIT) != 0u);
    link_commit_tx(&h1, d[2], H);
    CHECK(!h1.req_dirty && h1.req_min_tx_us == H);
    CHECK(link_rx(&h2, id, d, 8, H, H) == 1);
    H += LINK_PERIOD_US;
    CHECK(link_poll_tx(&h2, H, &id, d));
    link_commit_tx(&h2, d[2], H);
    CHECK(link_rx(&h1, id, d, 8, H, H) == 1);
    CHECK(h1.req_confirmed && link_can_act(&h1, REQ_DIAL_PERMIT, ST_DIAL_READY));

    HOST_STEP("初次确认时故障");
    /* --- #6: 初次确认期间的故障撤销请求，清故障后须重新申请 --- */
    Link j1, j2; uint32_t J = 13000000u;
    link_init(&j1, BOARD1, J); link_init(&j2, BOARD2, J);
    handshake(&j1, &j2, &J);
    link_set_board2_local(&j2, ST_FRICTION_VALID | ST_UPPER_VALID | ST_DIAL_READY, 0, 0);
    link_set_board1_request(&j1, REQ_DIAL_PERMIT);
    J += LINK_PERIOD_US;
    CHECK(send_to(&j1, &j2, &id, d, J) == 1);
    CHECK(j1.req_dirty == false && !j1.req_confirmed);
    link_set_board2_local(&j2, ST_FRICTION_VALID | ST_UPPER_VALID | ST_DIAL_READY, 7, 0);
    J += LINK_PERIOD_US;
    CHECK(send_to(&j2, &j1, &id, d, J) == 1);
    CHECK((j1.req_flags & REQ_DIAL_PERMIT) == 0u && !j1.req_confirmed);
    CHECK(!link_can_act(&j1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    link_set_board2_local(&j2, ST_FRICTION_VALID | ST_UPPER_VALID | ST_DIAL_READY, 0, 0);
    for (int i = 0; i < 4; ++i) {
        J += LINK_PERIOD_US;
        if (i % 2 == 0) send_to(&j2, &j1, NULL, NULL, J);
        else send_to(&j1, &j2, NULL, NULL, J);
    }
    CHECK((j1.req_flags & REQ_DIAL_PERMIT) == 0u);
    CHECK(!link_can_act(&j1, REQ_DIAL_PERMIT, ST_DIAL_READY));
    link_set_board1_request(&j1, REQ_DIAL_PERMIT);
    J += LINK_PERIOD_US; send_to(&j1, &j2, NULL, NULL, J);
    J += LINK_PERIOD_US; send_to(&j2, &j1, NULL, NULL, J);
    CHECK(link_can_act(&j1, REQ_DIAL_PERMIT, ST_DIAL_READY));

    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok link host tests\n"); return 0;
}
