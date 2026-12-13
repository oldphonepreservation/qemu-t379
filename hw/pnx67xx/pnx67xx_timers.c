/*
 * PNX67xx timers: MTU (0xC3101000, free running 31-bit counter) and
 * SCTU1 (0xC3102000, 16-bit counter with compare interrupt).
 * Both are clocked from the 13 MHz system clock through a prescaler.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "target/arm/cpu.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/host-utils.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "exec/icount.h"
#include "qemu/bswap.h"
#include "hw/pnx67xx/pnx67xx.h"

#define PNX_CLK_HZ 13000000ULL

/* ------------------------------------------------------------------ MTU */
OBJECT_DECLARE_SIMPLE_TYPE(PnxMtuState, PNX_MTU)

struct PnxMtuState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    bool running;
    uint32_t presc;
    uint64_t base_count;
    int64_t base_ns;
    uint32_t other[0x1000 / 4];
};

static uint64_t mtu_count(PnxMtuState *s)
{
    uint64_t c = s->base_count;

    if (s->running) {
        int64_t dt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->base_ns;

        /* ticks = dt * 13e6 / ((presc + 1) * 1e9); muldiv64 divisor is 32-bit */
        c += muldiv64(dt, 13, (s->presc + 1) * 1000);
    }
    return c & 0x7fffffff;
}

static void mtu_rebase(PnxMtuState *s)
{
    s->base_count = mtu_count(s);
    s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static uint64_t mtu_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxMtuState *s = opaque;

    switch (addr) {
    case 0x00:
        return s->running ? 1 : 0;
    case 0x04:
        return mtu_count(s);
    case 0x08:
        return s->presc;
    case 0xfd4:
        return 0xa8;            // MOD_CONF as read on the phone
    case 0xffc:
        return 0x30122500;      // module ID
    default:
        return s->other[addr / 4];
    }
}

static void mtu_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxMtuState *s = opaque;

    switch (addr) {
    case 0x00:
        mtu_rebase(s);
        if (val & 2) {
            s->base_count = 0;
        }
        s->running = val & 1;
        break;
    case 0x08:
        mtu_rebase(s);
        s->presc = val & 0xffff;
        break;
    default:
        s->other[addr / 4] = val;
        break;
    }
}

static const MemoryRegionOps mtu_ops = {
    .read = mtu_read,
    .write = mtu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void mtu_reset(DeviceState *dev)
{
    PnxMtuState *s = PNX_MTU(dev);

    s->running = false;
    s->presc = 0;
    s->base_count = 0;
    s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    memset(s->other, 0, sizeof(s->other));
}

static void mtu_realize(DeviceState *dev, Error **errp)
{
    PnxMtuState *s = PNX_MTU(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &mtu_ops, s, "pnx-mtu",
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
}

static const VMStateDescription vmstate_mtu = {
    .name = TYPE_PNX_MTU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(running, PnxMtuState),
        VMSTATE_UINT32(presc, PnxMtuState),
        VMSTATE_UINT64(base_count, PnxMtuState),
        VMSTATE_INT64(base_ns, PnxMtuState),
        VMSTATE_UINT32_ARRAY(other, PnxMtuState, 0x1000 / 4),
        VMSTATE_END_OF_LIST()
    }
};

static void mtu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = mtu_realize;
    dc->vmsd = &vmstate_mtu;
    device_class_set_legacy_reset(dc, mtu_reset);
}

static const TypeInfo mtu_info = {
    .name = TYPE_PNX_MTU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxMtuState),
    .class_init = mtu_class_init,
};

/* ----------------------------------------------------------------- SCTU */
OBJECT_DECLARE_SIMPLE_TYPE(PnxSctuState, PNX_SCTU)

#define SCTU_CR  0x00
#define SCTU_RR  0x04
#define SCTU_WR  0x08
#define SCTU_C0  0x0c
#define SCTU_C1  0x10
#define SCTU_C2  0x14
#define SCTU_C3  0x18
#define SCTU_SR  0x1c
#define SCTU_PR  0x20
#define SCTU_CR_EN    1
#define SCTU_CR_C0    0xc
#define SCTU_CR_OVF_IE 2       // stock OS: CR=3 (enable + overflow IRQ), 1 MHz tick
#define SCTU_SR_OVF   1
#define SCTU_SR_C0    2
#define SCTU_CR_C1    0x30     // compare channel 1: CR bits 4,5; SR bit 2 (the stock FCI card driver's timer)
#define SCTU_SR_C1    4

struct PnxSctuState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    QEMUTimer *ovf_timer;
    QEMUTimer *timer1;
    uint32_t cr, sr, pr, c[4];
    uint32_t base_count;
    int64_t base_ns;
    /* stock-OS boot shims (stand-ins for the stubbed DSPs) */
    bool boot_shims;
    bool skip_modem;
    uint32_t frame_irq;         // INTC source of the GSM frame interrupt
    bool modem_done;            // has the modem-skip patch been applied?
};

static uint64_t sctu_div(PnxSctuState *s)
{
    return 256 - (s->pr & 0xff);
}

static uint32_t sctu_count(PnxSctuState *s)
{
    uint64_t c = s->base_count;

    if (s->cr & SCTU_CR_EN) {
        int64_t dt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->base_ns;

        c += muldiv64(dt, 13, sctu_div(s) * 1000);
    }
    return c & 0xffff;
}

static void sctu_rebase(PnxSctuState *s)
{
    s->base_count = sctu_count(s);
    s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static void sctu_update_irq(PnxSctuState *s)
{
    /* Linux sets both CR bits 2 and 3 for the compare IRQ; the stock OS sets
     * only bit 2 and its ISR never acks, so a single bit must not raise it */
    qemu_set_irq(s->irq, ((s->sr & SCTU_SR_C0) && (s->cr & SCTU_CR_C0) == SCTU_CR_C0) ||
                         ((s->sr & SCTU_SR_C1) && (s->cr & SCTU_CR_C1) == SCTU_CR_C1) ||
                         ((s->sr & SCTU_SR_OVF) && (s->cr & SCTU_CR_OVF_IE)));
}

static void sctu_arm(PnxSctuState *s)
{
    if ((s->cr & SCTU_CR_EN) && (pnx_dfu_loader || (s->cr & SCTU_CR_OVF_IE))) { /* the DFU loader polls the flag with its IRQ off */
        uint32_t delta = (0x10000 - sctu_count(s)) & 0xffff;

        if (!delta) {
            delta = 0x10000;
        }
        timer_mod(s->ovf_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  muldiv64(delta, sctu_div(s) * 1000, 13) + 1);
    } else {
        timer_del(s->ovf_timer);
    }
    if ((s->cr & SCTU_CR_EN) && (s->cr & SCTU_CR_C0) == SCTU_CR_C0) {
        uint32_t delta = (s->c[0] - sctu_count(s)) & 0xffff;
        int64_t ns;

        if (!delta) {
            delta = 0x10000;
        }
        ns = muldiv64(delta, sctu_div(s) * 1000, 13);
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns + 1);
    } else {
        timer_del(s->timer);
    }
    if ((s->cr & SCTU_CR_EN) && (s->cr & SCTU_CR_C1) == SCTU_CR_C1) {
        uint32_t delta = (s->c[1] - sctu_count(s)) & 0xffff;

        if (!delta) {
            delta = 0x10000;
        }
        timer_mod(s->timer1, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  muldiv64(delta, sctu_div(s) * 1000, 13) + 1);
    } else {
        timer_del(s->timer1);
    }
}

/*
 * Stock OS helper: the power-on state table (0x22b02ee4, 0x34-byte entries)
 * waits for replies from the DSP (states 0x25..0x31) and has two
 * states (0x2f, 0x30) that consume the data of those replies.  With the
 * DSP stubbed none of that arrives, so turn the waits into plain steps and
 * make the two consumers no-ops (fn -> "bx lr" at 0x23f00800).  Disable
 * with T379_NO_SKIP_MODEM, though keep in mind the stock OS will hang without that.
 */
/* thumb stubs: push {lr}; movs r0,#pct; ldr r1,=veneer; blx r1; pop {pc}
 * - the replacement for states 0x2f/0x30 just advances the boot progress
 * bar (the real replies would have), through the veneer the generic step
 * function uses.  They sit in RAM that the FS driver zero-fills / reuses (and the
 * heap at 0x23f8xxxx is reused once the FS driver runs), so they are rewritten
 * on every call until the power-on table has moved past them. */
static void sctu_write_stubs(void)
{
    uint8_t buf[4];

    for (int k = 0; k < 2; k++) {
        /* k = 0: bar to 90 %; k = 1: plain "bx lr" (a 100 % call from here
         * waits forever for a NAND page-in whose completion never arrives) */
        uint32_t stub[4] = { 0xb500u | ((0x2000u | 90u) << 16),
                             0x4901u | (0x4788u << 16), 0xbd00, 0x205a1fc9 };
        uint32_t base = 0x23f00840 + k * 0x20;

        if (k) {
            stub[0] = 0x4770;
        }
        for (int j = 0; j < 4; j++) {
            stl_le_p(buf, stub[j]);
            address_space_write(&address_space_memory, base + 4 * j,
                                MEMTXATTRS_UNSPECIFIED, buf, 4);
        }
    }
}

static void sctu_skip_modem(PnxSctuState *sc)
{
    uint8_t buf[4];
    const uint32_t tbl = 0x22b02ee4;

    bool skip = sc->skip_modem;

    if (sc->modem_done) {
        if (skip) {
            sctu_write_stubs();
        }
        return;
    }
    address_space_read(&address_space_memory, tbl + 0x25 * 0x34 + 0xc,
                       MEMTXATTRS_UNSPECIFIED, buf, 4);
    if (ldl_le_p(buf) != 0x200f3e19) {
        return;
    }
    if (skip) {
        /* thumb stubs: push {lr}; movs r0,#pct; ldr r1,=veneer; blx r1; pop {pc}
         * - the replacement for states 0x2f/0x30 just advances the boot progress
         * bar (the real replies would have), through the veneer the generic step
         * function uses */
        sctu_write_stubs();
        for (int i = 0x25; i <= 0x31; i++) {
            uint32_t a = tbl + i * 0x34;

            address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                               buf, 4);
            if (ldl_le_p(buf) == 1) {
                stl_le_p(buf, 0);
                address_space_write(&address_space_memory, a,
                                    MEMTXATTRS_UNSPECIFIED, buf, 4);
            }
            if (i == 0x2f || i == 0x30) {
                stl_le_p(buf, 0x23f00841 + (i - 0x2f) * 0x20);
                address_space_write(&address_space_memory, a + 0xc,
                                    MEMTXATTRS_UNSPECIFIED, buf, 4);
            }
        }
    }
    sc->modem_done = true;
    if (sc->frame_irq) {
        /* GSM frame ISR (0xa3e70) only runs its tick path when this
         * low-memory mode byte is 1; normally the modem start-up sets it. */
        buf[0] = 1;
        address_space_write(&address_space_memory, 0x1e1cc,
                            MEMTXATTRS_UNSPECIFIED, buf, 1);
        /* the OS enables the GSM frame interrupt (request 48, FIQ) only
         * after the modem start-up we just skipped: do it for it */
        stl_le_p(buf, 0x0401011f);
        address_space_write(&address_space_memory, 0xC1100400 + 4 * sc->frame_irq,
                            MEMTXATTRS_UNSPECIFIED, buf, 4);
    }
    qemu_log_mask(LOG_UNIMP, "pnx-sctu: modem power-on waits skipped\n");
}

/*
 * The stock idle thread polls ("reasons not to sleep"
 * evaluator at 0xa4478) instead of reaching its WFI, because the modem never
 * programs a wake schedule.  Route the call at 0xa3a24 through an ARM stub
 * (placed in a zero gap at 0x203a4b74) that executes CP15 WFI first, so the
 * CPU halts until the next interrupt (frame FIQ) and virtual time jumps.
 */
static void sctu_idle_wfi(void)
{
    static bool done;
    uint8_t buf[12];
    const uint32_t call = 0x200a3a24, stub = 0x203a4b74;
    uint32_t off, hw1, hw2;

    if (done) {
        return;
    }
    address_space_read(&address_space_memory, call, MEMTXATTRS_UNSPECIFIED,
                       buf, 4);
    if (ldl_le_p(buf) != 0xfd28f000) {      /* bl 0xa4478 */
        return;
    }
    address_space_read(&address_space_memory, stub, MEMTXATTRS_UNSPECIFIED,
                       buf, 12);
    if (ldl_le_p(buf) || ldl_le_p(buf + 4) || ldl_le_p(buf + 8)) {
        return;
    }
    stl_le_p(buf, 0xee070f90);              /* mcr p15,0,r0,c7,c0,4: WFI */
    stl_le_p(buf + 4, 0xe51ff004);          /* ldr pc,[pc,#-4] */
    stl_le_p(buf + 8, 0x200a4479);          /* -> evaluator (thumb) */
    address_space_write(&address_space_memory, stub, MEMTXATTRS_UNSPECIFIED,
                        buf, 12);
    off = stub - ((call + 4) & ~3u);        /* BLX imm, ARM target */
    hw1 = 0xf000 | ((off >> 12) & 0x7ff);
    hw2 = 0xe800 | ((off >> 1) & 0x7ff);
    stl_le_p(buf, hw1 | (hw2 << 16));
    address_space_write(&address_space_memory, call, MEMTXATTRS_UNSPECIFIED,
                        buf, 4);
    done = true;
    qemu_log_mask(LOG_UNIMP, "pnx-sctu: idle WFI stub installed\n");
}

/*
 * Stock OS boot shim: the soft-timer service (process 1)
 * starts in state A, which does not process frame ticks, and only moves to
 * state B on the event service's "app volume ready" notice.  That notice
 * needs the power-on sequencer to get past process 0x66, which sleeps on a
 * soft timer, which in turn needs state B.  The real phone is already in
 * state B by then (cause unknown); let the first frame tick do the same
 * transition by retargeting the state-A record keyed 0x00af0093.
 */
static void sctu_early_b(void)
{
    static bool logged;
    uint8_t buf[4];

    /* only once the service's stage-1 init has run (ready byte == 1) */
    address_space_read(&address_space_memory, 0x22f2b534,
                       MEMTXATTRS_UNSPECIFIED, buf, 1);
    if (buf[0] != 1) {
        return;
    }
    address_space_read(&address_space_memory, 0x212fe598,
                       MEMTXATTRS_UNSPECIFIED, buf, 4);
    if (ldl_le_p(buf) != 0x00af0093) {
        return;
    }
    stl_le_p(buf, 0x00010053);
    address_space_write(&address_space_memory, 0x212fe598,
                        MEMTXATTRS_UNSPECIFIED, buf, 4);
    if (!logged) {
        logged = true;
        qemu_log_mask(LOG_UNIMP, "pnx-sctu: early state-B shim installed\n");
    }
}

static void sctu_ovf_fire(void *opaque)
{
    PnxSctuState *s = opaque;

    if (s->boot_shims) {
        sctu_early_b();
        sctu_idle_wfi();
        sctu_skip_modem(s);
    }

    s->sr |= SCTU_SR_OVF;
    sctu_update_irq(s);
    sctu_arm(s);
}

static void sctu_fire1(void *opaque)
{
    PnxSctuState *s = opaque;

    s->sr |= SCTU_SR_C1;
    sctu_update_irq(s);
}

static void sctu_fire(void *opaque)
{
    PnxSctuState *s = opaque;

    s->sr |= SCTU_SR_C0;
    sctu_update_irq(s);
}

static uint64_t sctu_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxSctuState *s = opaque;

    switch (addr) {
    case SCTU_CR:
        return s->cr;
    case SCTU_RR:
        return 0;            // real phone: +4 reads 0
    case SCTU_WR:
        return sctu_count(s);
    case SCTU_C0 ... SCTU_C3:
        return s->c[(addr - SCTU_C0) / 4];
    case SCTU_SR:
        return s->sr;
    case SCTU_PR:
        return s->pr;
    default:
        return 0;
    }
}

static void sctu_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxSctuState *s = opaque;

    switch (addr) {
    case SCTU_CR:
        sctu_rebase(s);
        s->cr = val & 0xffff;
        sctu_rebase(s);
        sctu_arm(s);
        break;
    case SCTU_RR:
        sctu_rebase(s);
        s->base_count = val & 0xffff;
        sctu_arm(s);
        break;
    case SCTU_C0 ... SCTU_C3:
        s->c[(addr - SCTU_C0) / 4] = val & 0xffff;
        if (addr == SCTU_C0 || addr == SCTU_C1) {
            sctu_arm(s);
        }
        break;
    case SCTU_SR:
        s->sr &= val | ~0xffu;  /* write 0 clears, 1 leaves the bit alone */
        break;
    case SCTU_PR:
        sctu_rebase(s);
        s->pr = val & 0xff;
        sctu_arm(s);
        break;
    default:
        break;
    }
    sctu_update_irq(s);
}

static const MemoryRegionOps sctu_ops = {
    .read = sctu_read,
    .write = sctu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void sctu_reset(DeviceState *dev)
{
    PnxSctuState *s = PNX_SCTU(dev);

    timer_del(s->timer);
    timer_del(s->timer1);
    timer_del(s->ovf_timer);
    s->cr = s->sr = s->pr = 0;
    memset(s->c, 0, sizeof(s->c));
    s->base_count = 0;
    s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    sctu_update_irq(s);
}

static void sctu_realize(DeviceState *dev, Error **errp)
{
    PnxSctuState *s = PNX_SCTU(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &sctu_ops, s, "pnx-sctu",
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sctu_fire, s);
    s->timer1 = timer_new_ns(QEMU_CLOCK_VIRTUAL, sctu_fire1, s);
    s->ovf_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sctu_ovf_fire, s);
}

static const VMStateDescription vmstate_sctu = {
    .name = TYPE_PNX_SCTU,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(cr, PnxSctuState),
        VMSTATE_UINT32(sr, PnxSctuState),
        VMSTATE_UINT32(pr, PnxSctuState),
        VMSTATE_UINT32_ARRAY(c, PnxSctuState, 4),
        VMSTATE_UINT32(base_count, PnxSctuState),
        VMSTATE_INT64(base_ns, PnxSctuState),
        VMSTATE_TIMER_PTR(timer, PnxSctuState),
        VMSTATE_TIMER_PTR(ovf_timer, PnxSctuState),
        VMSTATE_TIMER_PTR(timer1, PnxSctuState),
        VMSTATE_BOOL(modem_done, PnxSctuState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sctu_props[] = {
    DEFINE_PROP_BOOL("boot-shims", PnxSctuState, boot_shims, false),
    DEFINE_PROP_BOOL("skip-modem", PnxSctuState, skip_modem, true),
    DEFINE_PROP_UINT32("frame-irq", PnxSctuState, frame_irq, 0),
};

static void sctu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = sctu_realize;
    dc->vmsd = &vmstate_sctu;
    device_class_set_props(dc, sctu_props);
    device_class_set_legacy_reset(dc, sctu_reset);
}

static const TypeInfo sctu_info = {
    .name = TYPE_PNX_SCTU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxSctuState),
    .class_init = sctu_class_init,
};

static void pnx_timers_register_types(void)
{
    type_register_static(&mtu_info);
    type_register_static(&sctu_info);
}
type_init(pnx_timers_register_types)

/* 
 * Frame timer at 0xC3201000 (GSM frame clock): +0 counter 0 .. 4*(+0xC)-1
 * at 13 MHz / 3, so +0xC = 0x1388 gives the 4.615 ms frame.  +4 is the
 * long sleep counter, +8 control/status (bits 5/6 = status, 7/8 = enables;
 * layout partly guessed from the firmware and a hardware dump).  The wrap
 * sets status bit 5; the interrupt line follows (status & bit 7).
 */
OBJECT_DECLARE_SIMPLE_TYPE(PnxFreerunState, PNX_FREERUN)

struct PnxFreerunState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    qemu_irq sync_irq;          // frame-sync pulse (INTC source 21)
    QEMUTimer *sync_timer;
    bool sync_hi;
    uint32_t reg[8];            // +0x00 .. +0x1c */
    uint32_t status;
    int64_t base_ns;
};

static int64_t freerun_period_ns(PnxFreerunState *s)
{
    uint32_t p = (s->reg[3] & 0xffff) * 4;

    if (!p) {
        p = 20000;
    }
    return (int64_t)p * 3000 / 13;
}

static int64_t freerun_irq_period_ns(PnxFreerunState *s)
{
    /* one wake-up IRQ per 8 GSM frames (~37 ms): the OS credits the elapsed frames,
     * so the OS clock then follows virtual time */
    return freerun_period_ns(s) * 8;
}

static void freerun_update(PnxFreerunState *s)
{
    /* edge style: raised on every wrap, the INTC drops it when it delivers it */
    if (s->status) {
        qemu_set_irq(s->irq, 1);
        s->status = 0;
    }
}

static void freerun_tick(void *opaque)
{
    PnxFreerunState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    s->status = 1;
    freerun_update(s);
    timer_mod(s->timer, now + freerun_irq_period_ns(s));
}

/* Frame-sync pulse: high for the first ~20 us of every frame (the counter
 * reads 0..~90 then); the stock OS polls it in INTC raw status with the
 * counter to align itself to the frame boundary after sleep. */
static void freerun_sync(void *opaque)
{
    PnxFreerunState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t per = freerun_period_ns(s);

    s->sync_hi = !s->sync_hi;
    if (s->sync_hi) {
        s->reg[2] |= 0x80;      // frame boundary: capture/sync latch set
    }
    qemu_set_irq(s->sync_irq, s->sync_hi);
    if (s->sync_hi) {
        timer_mod(s->sync_timer, now + 20000);
    } else {
        int64_t next = s->base_ns + ((now - s->base_ns) / per + 1) * per;

        timer_mod(s->sync_timer, next);
    }
}

static uint64_t freerun_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxFreerunState *s = opaque;

    switch (addr) {
    case 0: {
        int64_t ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->base_ns;
        int64_t per = freerun_period_ns(s);

        return (uint64_t)(ns % per) * 13 / 3000;
    }
    case 8:
        qemu_log_mask(LOG_UNIMP, "pnx-freerun: read 0x%02x pc=%08x\n", (unsigned)addr, ARM_CPU(first_cpu)->env.regs[15]);
        return s->reg[2];           /* bit 7: capture/sync latch, set at each frame boundary, cleared by writing 0 */
    default:
        qemu_log_mask(LOG_UNIMP, "pnx-freerun: read 0x%02x pc=%08x\n", (unsigned)addr, ARM_CPU(first_cpu)->env.regs[15]);
        return s->reg[(addr / 4) & 7];
    }
}

static void freerun_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    PnxFreerunState *s = opaque;

    qemu_log_mask(LOG_UNIMP, "pnx-freerun: write 0x%02x <- 0x%x pc=%08x\n", (unsigned)addr, (unsigned)val, ARM_CPU(first_cpu)->env.regs[15]);
    if (addr < 0x20) {
        s->reg[(addr / 4) & 7] = val;
    }
    freerun_update(s);
}

static const MemoryRegionOps freerun_ops = {
    .read = freerun_read,
    .write = freerun_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void freerun_realize(DeviceState *dev, Error **errp)
{
    PnxFreerunState *s = PNX_FREERUN(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &freerun_ops, s,
                          "pnx-freerun", 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->sync_irq);
    s->sync_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, freerun_sync, s);
    timer_mod(s->sync_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + freerun_period_ns(s));
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, freerun_tick, s);
    s->reg[3] = 0x1388;
    s->reg[2] = 0x80;
    s->base_ns = 0;
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                        freerun_period_ns(s));
}

static const VMStateDescription vmstate_freerun = {
    .name = TYPE_PNX_FREERUN,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(sync_hi, PnxFreerunState),
        VMSTATE_UINT32_ARRAY(reg, PnxFreerunState, 8),
        VMSTATE_UINT32(status, PnxFreerunState),
        VMSTATE_INT64(base_ns, PnxFreerunState),
        VMSTATE_TIMER_PTR(timer, PnxFreerunState),
        VMSTATE_TIMER_PTR(sync_timer, PnxFreerunState),
        VMSTATE_END_OF_LIST()
    }
};

static void freerun_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = freerun_realize;
    dc->vmsd = &vmstate_freerun;
}

static const TypeInfo freerun_info = {
    .name = TYPE_PNX_FREERUN,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxFreerunState),
    .class_init = freerun_class_init,
};

static void pnx_freerun_register_types(void)
{
    type_register_static(&freerun_info);
}
type_init(pnx_freerun_register_types)

/* 
 * clock edge 0xC3104000: the stock firmware waits for bit 14 of +0x200 to change
 * (a 32 kHz domain synchronisation); everything else reads as zero.
 */
OBJECT_DECLARE_SIMPLE_TYPE(PnxClkEdgeState, PNX_CLKEDGE)

struct PnxClkEdgeState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
};

static uint64_t clkedge_read(void *opaque, hwaddr addr, unsigned size)
{
    static int n;

    if (addr == 0x200) {
        int64_t ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        return ((uint64_t)(ns * 32768 / 1000000000) & 1) << 14;
    }
    if (n++ < 200) {
        qemu_log_mask(LOG_UNIMP, "pnx-c3104: read  0x%03x\n", (unsigned)addr);
    }
    return 0;
}

static void clkedge_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    static int n;

    if (n++ < 200) {
        qemu_log_mask(LOG_UNIMP, "pnx-c3104: write 0x%03x <- 0x%x\n",
                      (unsigned)addr, (unsigned)val);
    }
}

static const MemoryRegionOps clkedge_ops = {
    .read = clkedge_read,
    .write = clkedge_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void clkedge_realize(DeviceState *dev, Error **errp)
{
    PnxClkEdgeState *s = PNX_CLKEDGE(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &clkedge_ops, s,
                          "pnx-clkedge", 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
}

static void clkedge_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = clkedge_realize;
}

static const TypeInfo clkedge_info = {
    .name = TYPE_PNX_CLKEDGE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxClkEdgeState),
    .class_init = clkedge_class_init,
};

static void pnx_clkedge_register_types(void)
{
    type_register_static(&clkedge_info);
}
type_init(pnx_clkedge_register_types)
