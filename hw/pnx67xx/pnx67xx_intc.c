/*
 * PNX67xx interrupt controller (INTC at 0xC1100000)
 *
 * Register layout from the Acer E130 kernel, verified on the T379:
 *   +0x000 PRIOMASK_IRQ  +0x004 PRIOMASK_FIQ
 *   +0x100 VECTOR_IRQ    (source << 3, 0 = nothing pending)
 *   +0x400 + 4*n  REQUEST_n (n = 1..64), write-enable bits select the fields
 * Inputs are modelled as logical "asserted" levels: the per-source ACTLOW
 * bit is stored but not applied (devices here already deliver asserted=1).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "hw/pnx67xx/pnx67xx.h"

OBJECT_DECLARE_SIMPLE_TYPE(PnxIntcState, PNX_INTC)

#define REQ_PRIO_MASK   0x1f
#define REQ_TARGET_FIQ  (1u << 8)
#define REQ_ENABLE      (1u << 16)
#define REQ_ACTLOW      (1u << 17)
#define REQ_WE_ACTLOW   (1u << 25)
#define REQ_WE_ENABLE   (1u << 26)
#define REQ_WE_TARGET   (1u << 27)
#define REQ_WE_PRIO     (1u << 28)
#define REQ_CLR_SWINT   (1u << 29)

struct PnxIntcState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq fiq;
    uint32_t priomask[2];
    uint32_t req[PNX_INTC_NSRC + 1];
    bool level[PNX_INTC_NSRC + 1];
    uint64_t edge_mask;         /* sources whose level drops when delivered */
    bool sync_raw;              /* frame-sync pulse level (raw status bit 21) */
    bool frame_latch;           /* an edge source was delivered: status bit 10 */
};

static int intc_best_t(PnxIntcState *s, int fiq)
{
    int n, best = 0, bestp = -1;

    for (n = 1; n <= PNX_INTC_NSRC; n++) {
        int prio = s->req[n] & REQ_PRIO_MASK;

        if (s->level[n] && (s->req[n] & REQ_ENABLE) &&
            !!(s->req[n] & REQ_TARGET_FIQ) == fiq &&
            prio > (int)s->priomask[fiq] && prio > bestp) {
            best = n;
            bestp = prio;
        }
    }
    return best;
}

static void intc_update(PnxIntcState *s)
{
    qemu_set_irq(s->irq, intc_best_t(s, 0) != 0);
    qemu_set_irq(s->fiq, intc_best_t(s, 1) != 0);
}

static void intc_set_sync(void *opaque, int n, int level)
{
    PnxIntcState *s = opaque;

    s->sync_raw = level;
}

static void intc_set_irq(void *opaque, int n, int level)
{
    PnxIntcState *s = opaque;

    if (n >= 1 && n <= PNX_INTC_NSRC) {
        s->level[n] = level;
        intc_update(s);
    }
}

static uint64_t intc_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxIntcState *s = opaque;

    switch (addr) {
    case 0x000:
        return s->priomask[0];
    case 0x004:
        return s->priomask[1];
    case 0x100:
    case 0x104: {
        int v = intc_best_t(s, addr == 0x104);

        if (v) {
            static int cnt[PNX_INTC_NSRC + 1];

            if (cnt[v]++ < 20 || (cnt[v] & (cnt[v] - 1)) == 0) {
                qemu_log_mask(LOG_UNIMP, "pnx-intc: vector %s src %d (#%d)\n",
                              addr == 0x104 ? "FIQ" : "IRQ", v, cnt[v]);
            }
            if (s->edge_mask & (1ull << (v - 1))) {
                s->level[v] = false;
                s->frame_latch = true;
                intc_update(s);
            }
        }
        return v << 3;
    }
    case 0x200:
    case 0x204: {
        /* pending & enabled, one bit per source (bit = source number mod 32;
         * layout guessed - the stock OS only polls it) */
        uint32_t v = 0;
        int n;

        for (n = (addr == 0x200 ? 0 : 32); n < (addr == 0x200 ? 32 : 64) + 1 && n <= PNX_INTC_NSRC; n++) {
            if (n >= 1 && s->level[n] && (s->req[n] & REQ_ENABLE)) {
                v |= 1u << (n & 31);
            }
        }
        if (addr == 0x200 && s->frame_latch) {
            v |= 1u << 10;   /* frame event seen by the GSM frame ISR */
        }
        if (addr == 0x200 && s->sync_raw) {
            v |= 1u << 21;   /* GSM frame-sync pulse: polled only, no vector */
        }
        return v;
    }
    default:
        if (addr >= 0x404 && addr < 0x404 + 4 * PNX_INTC_NSRC && !(addr & 3)) {
            /* bit 31 reads back as the pending (input asserted) flag */
            return s->req[(addr - 0x400) / 4] |
                   (s->level[(addr - 0x400) / 4] ? 0x80000000u : 0);
        }
        qemu_log_mask(LOG_UNIMP, "pnx-intc: read 0x%03x\n", (unsigned)addr);
        return 0;
    }
}

static void intc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxIntcState *s = opaque;

    switch (addr) {
    case 0x000:
        s->priomask[0] = val & REQ_PRIO_MASK;
        qemu_log_mask(LOG_UNIMP, "pnx-intc: PRIOMASK_IRQ <- 0x%x\n", (uint32_t)val);
        break;
    case 0x004:
        s->priomask[1] = val & REQ_PRIO_MASK;
        qemu_log_mask(LOG_UNIMP, "pnx-intc: PRIOMASK_FIQ <- 0x%x\n", (uint32_t)val);
        break;
    default:
        if (addr >= 0x404 && addr < 0x404 + 4 * PNX_INTC_NSRC && !(addr & 3)) {
            uint32_t *r = &s->req[(addr - 0x400) / 4];

            qemu_log_mask(LOG_UNIMP, "pnx-intc: REQUEST_%u <- 0x%x pc=%08x\n",
                          (unsigned)((addr - 0x400) / 4), (uint32_t)val,
                          current_cpu ? ARM_CPU(current_cpu)->env.regs[15] : 0);

            if (val & REQ_WE_PRIO) {
                *r = (*r & ~REQ_PRIO_MASK) | (val & REQ_PRIO_MASK);
            }
            if (val & REQ_WE_TARGET) {
                *r = (*r & ~REQ_TARGET_FIQ) | (val & REQ_TARGET_FIQ);
            }
            if (val & REQ_WE_ENABLE) {
                *r = (*r & ~REQ_ENABLE) | (val & REQ_ENABLE);
            }
            if (val & REQ_WE_ACTLOW) {
                *r = (*r & ~REQ_ACTLOW) | (val & REQ_ACTLOW);
            }
        } else {
            qemu_log_mask(LOG_UNIMP, "pnx-intc: write 0x%03x <- 0x%x\n",
                          (unsigned)addr, (uint32_t)val);
        }
        break;
    }
    intc_update(s);
}

static const MemoryRegionOps intc_ops = {
    .read = intc_read,
    .write = intc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void intc_reset(DeviceState *dev)
{
    PnxIntcState *s = PNX_INTC(dev);

    memset(s->req, 0, sizeof(s->req));
    memset(s->level, 0, sizeof(s->level));
    s->priomask[0] = s->priomask[1] = 0;
    intc_update(s);
}

static void intc_realize(DeviceState *dev, Error **errp)
{
    PnxIntcState *s = PNX_INTC(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &intc_ops, s, "pnx-intc",
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->fiq);
    qdev_init_gpio_in(dev, intc_set_irq, PNX_INTC_NSRC + 1);
    qdev_init_gpio_in_named(dev, intc_set_sync, "frame-sync", 1);
}

static const VMStateDescription vmstate_intc = {
    .name = TYPE_PNX_INTC,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(sync_raw, PnxIntcState),
        VMSTATE_BOOL(frame_latch, PnxIntcState),
        VMSTATE_UINT32_ARRAY(priomask, PnxIntcState, 2),
        VMSTATE_UINT32_ARRAY(req, PnxIntcState, PNX_INTC_NSRC + 1),
        VMSTATE_BOOL_ARRAY(level, PnxIntcState, PNX_INTC_NSRC + 1),
        VMSTATE_END_OF_LIST()
    }
};

static const Property intc_props[] = {
    DEFINE_PROP_UINT64("edge-mask", PnxIntcState, edge_mask, 0),
};

static void intc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_props(dc, intc_props);

    dc->realize = intc_realize;
    dc->vmsd = &vmstate_intc;
    device_class_set_legacy_reset(dc, intc_reset);
}

static const TypeInfo intc_info = {
    .name = TYPE_PNX_INTC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxIntcState),
    .class_init = intc_class_init,
};

static void pnx_intc_register_types(void)
{
    type_register_static(&intc_info);
}
type_init(pnx_intc_register_types)
