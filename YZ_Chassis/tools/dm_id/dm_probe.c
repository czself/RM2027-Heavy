#include "dm_probe.h"

static bool read_reg(uint32_t bus, uint32_t id, uint32_t reg, DmReply *reply)
{
    const uint32_t lo = id | (DM_READ << 16) | (reg << 24);
    for (unsigned n = 0; n < 2; n++) {
        if (exchange(bus, lo, 0, reply) && reply->len == 8 &&
            reply->lo == lo && reply->src < 0x7ff) return true;
    }
    return false;
}

static bool read_field(volatile DmFound *f, uint32_t reg, volatile uint32_t *field)
{
    DmReply reply;
    if (!read_reg(f->bus, f->id, reg, &reply) || reply.src != f->master) return false;
    *field = reply.hi;
    return true;
}

/* 以响应 ID、回显的四字节请求头和寄存器值交叉校验。 */
static bool identify(uint32_t bus, uint32_t id, volatile DmFound *f)
{
    DmReply reply;
    if (!read_reg(bus, id, DM_VERSION, &reply)) return false;
    f->bus = bus;
    f->id = id;
    f->master = reply.src;
    f->version = reply.hi;
    uint32_t master = 0, esc = 0;
    f->valid = read_field(f, DM_ESC, &esc) && esc == id &&
               read_field(f, DM_MASTER, &master) && master == f->master &&
               read_field(f, DM_MODE, &f->mode) && f->mode >= 1 && f->mode <= 4;
    if (read_field(f, DM_P, &f->pmax) && read_field(f, DM_V, &f->vmax) &&
        read_field(f, DM_T, &f->tmax)) f->valid |= 2u;
    return true;
}

void scan(void)
{
    report.phase = 2;
    report.total = 0;
    for (uint32_t bus = 1; bus <= 2; bus++) {
        if (DM_SCAN_BUS && DM_SCAN_BUS != bus) continue;
        for (uint32_t id = 1; id <= DM_MAX; id++) {
            if (identify(bus, id, &report.found[report.total])) report.total++;
            if (report.sent[bus-1] == 0 && report.tx_fail[bus-1] >= 4) break;
        }
    }
    report.result = SCANNED;
}

#ifdef DM_ALLOW_ID
static bool matches(const DmRequest *req, const volatile DmFound *d, uint32_t id)
{
    return (d->valid & 1u) && d->bus == req->bus && d->id == id &&
           d->version == req->version && d->master == req->master && d->mode == req->mode;
}

void change(const DmRequest *req)
{
    /* 必须先完成独立扫描。相同 ID 的不同设备无法凭 CAN 可靠区分，
     * 调用方须核对通电达妙总数与不同地址总数。每次运行最多处理一个新号。 */
    if (report.phase != 2 || report.result != SCANNED || req->bus < 1 || req->bus > 2 ||
        !req->old_id || req->old_id > DM_MAX || !req->new_id || req->new_id > DM_MAX ||
        req->master >= 0x7ff || req->new_id == req->master) {
        report.result = INVALID;
        return;
    }
    report.phase = 3;
    bool matched = false;
    uint32_t mask = 0;
    for (unsigned i = 0; i < report.total; ++i) {
        const volatile DmFound *d = &report.found[i];
        if (d->bus != req->bus || !(d->valid & 1) || !d->id || d->id > DM_MAX ||
            (mask & (1u << d->id)) || d->master == req->new_id) {
            report.result = AMBIGUOUS;
            return;
        }
        mask |= 1u << d->id;
        if (matches(req, d, req->old_id)) matched = true;
    }
    if (!matched || mask != req->expected_mask || report.errors ||
        report.tx_fail[req->bus - 1] ||
        (req->new_id != req->old_id && (mask & (1u << req->new_id)))) {
        report.result = AMBIGUOUS;
        return;
    }
    if (req->new_id == req->old_id) {
        report.result = MATCHED;
        return;
    }
    const uint32_t bus = req->bus, old = req->old_id, target = req->new_id;
    DmReply r;
    if (read_reg(bus, target, DM_VERSION, &r) || read_reg(bus, target, DM_ESC, &r) ||
        !identify(bus, old, &report.after) || !matches(req, &report.after, old) ||
        report.errors || report.tx_fail[bus - 1]) {
        report.result = CHECK_FAILED;
        return;
    }
    /* 只允许写 ESC_ID 一次，不写反馈号、模式、零位，不自动重试写入。 */
    const uint32_t cmd = (DM_WRITE << 16) | (DM_ESC << 24);
    report.phase = 4;
    report.result = WRITE_FAILED;
    report.ack_write = exchange(bus, old | cmd, target, &r) && r.src == req->master &&
        r.len == 8 && (r.lo == (old | cmd) || r.lo == (target | cmd)) && r.hi == target;
    delay_ms(10);
    if (!identify(bus, target, &report.after) || !matches(req, &report.after, target)) return;
    report.result = TEMPORARY;
    if (read_reg(bus, old, DM_VERSION, &r) || report.tx_fail[bus - 1] || report.errors) return;
    /* 某些固件写入时立即换号，回显本身不能证明成功。新地址多项回读一致才存。 */
    report.phase = 5;
    const uint32_t save = target | (DM_SAVE << 16) | (1u << 24);
    report.ack_save = exchange(bus, save, 0, &r) && r.src == req->master &&
                      (r.len == 4 || r.len == 8) && r.lo == save;
    delay_ms(60);
    report.phase = 6;
    report.result = VERIFY_FAILED;
    if (!identify(bus, target, &report.after) || !matches(req, &report.after, target) ||
        read_reg(bus, old, DM_VERSION, &r) || report.tx_fail[bus - 1] || report.errors) return;
    report.result = report.ack_save ? CHANGED : STORE_UNCONFIRMED;
}
#endif
