/*
 * PNX67xx "ViRen" video renderer / mixer (0xC2200000, INTC source 36).
 *
 * The stock OS drives it through a descriptor list. The driver resets the
 * block (+FF4 power-down toggle), clears and enables the three interrupt
 * bits (+FE8 / +FDC), then submits a job with +00C = list pointer and
 * +000 = 1.  The ISR reads +FE0 and acknowledges through +FE8:
 *   bit0 job done, bit1 / bit2 error events (separate client callbacks).
 * +FFC reads back the module ID 0x3600.  The interrupt registers follow the
 * usual NXP layout (FD8 clear-enable, FDC set-enable, FE0 status,
 * FE4 enable, FE8 clear-status, FEC set-status).
 *
 * A job is rendered when it is submitted (tile by tile, see viren_compose) and
 * completes after a short delay.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "hw/pnx67xx/pnx67xx.h"
#include "system/address-spaces.h"

#define VIREN_ID        0x3600
#define VIREN_KEY565    0xF83F      // color-key pixel
#define VIREN_JOB_NS    200000      // one job takes ~0.2 ms

OBJECT_DECLARE_SIMPLE_TYPE(PnxVirenState, PNX_VIREN)

struct PnxVirenState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t regs[0x1000 / 4];
    uint32_t status;
    uint32_t enable;
    bool busy;
    QEMUTimer *done_timer;
    qemu_irq irq;
};

static void viren_update(PnxVirenState *s)
{
    qemu_set_irq(s->irq, !!(s->status & s->enable));
}

/*
 * Job format (as seen from the stock display driver):
 *   head node : word0 -> first tile entry, word2 = output base,
 *               word5 = output pitch (bytes).  The tile ring is closed
 *               through the head node (the last entry's next == head).
 *   tile entry (8 words): +00 next, +04 prev, +08 layer A descriptor,
 *               +0C layer B descriptor, +10 tile id (row << 8 | col) ...
 *   layer descriptor: +10 source x (1/32 px), +14 source y (1/32 px),
 *               +18 destination (y << 16 | x), +1C window size 0x120012
 *               (18x18 samples around a 16x16 output tile), +08 -> surface
 *               (base +0, size +0x10 = h << 16 | w, pitch +0x14).
 * Each job renders only the tiles on its list (partial updates such as the
 * battery icon list a handful); everything else in the output buffer is left
 * as it was.  Layer B lies underneath layer A: layer A's colour-key pixels
 * (magenta, see VIREN_KEY565) show it through.  As an example with the idle screen, the
 * status bar and soft keys are layered over top the wallpaper.  Only the 1:1 copy is
 * modelled (source and destination positions are the same on every job seen).
 */
#define VIREN_TILE 16
#define VIREN_MAX_TILES 1024

static bool viren_surface(uint32_t desc, uint32_t *sf, uint32_t *pos)
{
    uint32_t p[9];

    return desc &&
           !address_space_read(&address_space_memory, desc,
                               MEMTXATTRS_UNSPECIFIED, p, 36) &&
           !address_space_read(&address_space_memory, p[2],
                               MEMTXATTRS_UNSPECIFIED, sf, 32) &&
           ((pos[0] = p[4] >> 5), (pos[1] = p[5] >> 5), (pos[2] = p[6]), true);
}

static void viren_compose(PnxVirenState *s)
{
    uint32_t head = s->regs[0xc / 4], n0[8], e, count = 0;
    uint32_t dpitch;

    if (address_space_read(&address_space_memory, head, MEMTXATTRS_UNSPECIFIED, n0, 32)) {
        return;
    }
    dpitch = n0[5];
    if (!n0[2] || !dpitch) {
        return;
    }
    for (e = n0[0]; e && e != head && count < VIREN_MAX_TILES; count++) {
        uint32_t t[8], sa[8], sb[8], pa[3], pb[3], r;
        bool ha, hb;

        if (address_space_read(&address_space_memory, e, MEMTXATTRS_UNSPECIFIED, t, 32)) {
            break;
        }
        ha = viren_surface(t[2], sa, pa);
        hb = viren_surface(t[3], sb, pb);
        if (ha || hb) {
            uint32_t dx = (ha ? pa[2] : pb[2]) & 0xffff;
            uint32_t dy = (ha ? pa[2] : pb[2]) >> 16;
            uint32_t *sfa = ha ? sa : sb, *pp = ha ? pa : pb;

            if (!sfa[0] || !(sfa[4] & 0xffff) || !(sfa[4] >> 16)) {
                goto next;
            }
            for (r = 0; r < VIREN_TILE; r++) {
                uint16_t a[VIREN_TILE], b[VIREN_TILE];
                uint32_t x;

                if (address_space_read(&address_space_memory,
                                       sfa[0] + (pp[1] + r) * sfa[5] + pp[0] * 2,
                                       MEMTXATTRS_UNSPECIFIED, a, sizeof(a))) {
                    break;
                }
                if (ha && hb && sb[0] != sa[0] &&
                    !address_space_read(&address_space_memory,
                                        sb[0] + (pb[1] + r) * sb[5] + pb[0] * 2,
                                        MEMTXATTRS_UNSPECIFIED, b, sizeof(b))) {
                    for (x = 0; x < VIREN_TILE; x++) {
                        if (le16_to_cpu(a[x]) == VIREN_KEY565) {
                            a[x] = b[x];
                        }
                    }
                }
                address_space_write(&address_space_memory,
                                    n0[2] + (dy + r) * dpitch + dx * 2,
                                    MEMTXATTRS_UNSPECIFIED, a, sizeof(a));
            }
        }
next:
        e = t[0];
    }
}

static void viren_done(void *opaque)
{
    PnxVirenState *s = opaque;

    s->busy = false;
    s->regs[0] &= ~1u;
    s->status |= 1;
    viren_update(s);
}

static uint64_t viren_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxVirenState *s = opaque;

    switch (addr) {
    case 0xfe0:
        return s->status;
    case 0xfe4:
        return s->enable;
    case 0xffc:
        return VIREN_ID;
    default:
        return s->regs[addr / 4];
    }
}

static void viren_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxVirenState *s = opaque;

    switch (addr) {
    case 0xfd8:
        s->enable &= ~val;
        break;
    case 0xfdc:
        s->enable |= val;
        break;
    case 0xfe8:
        s->status &= ~val;
        break;
    case 0xfec:
        s->status |= val;
        break;
    case 0xff4:
        s->regs[addr / 4] = val;
        if (val & 1) {              // power-down & reset
            timer_del(s->done_timer);
            s->busy = false;
            s->status = 0;
            s->enable = 0;
            s->regs[0] = 0;
        }
        break;
    case 0x000:
        s->regs[0] = val;
        if ((val & 1) && !s->busy) {
            qemu_log_mask(LOG_UNIMP, "pnx-viren: job list=0x%08x cfg=0x%x\n",
                          s->regs[0xc / 4], s->regs[1]);
            viren_compose(s);
            s->busy = true;
            timer_mod(s->done_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + VIREN_JOB_NS);
        }
        break;
    default:
        s->regs[addr / 4] = val;
        break;
    }
    viren_update(s);
}

static const MemoryRegionOps viren_ops = {
    .read = viren_read,
    .write = viren_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void viren_realize(DeviceState *dev, Error **errp)
{
    PnxVirenState *s = PNX_VIREN(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &viren_ops, s, "pnx-viren",
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    s->done_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, viren_done, s);
}

static int viren_post_load(void *opaque, int version_id)
{
    PnxVirenState *s = opaque;

    if (s->busy) {
        timer_mod(s->done_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + VIREN_JOB_NS);
    }
    viren_update(s);
    return 0;
}

static const VMStateDescription vmstate_viren = {
    .name = "pnx67xx-viren",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = viren_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, PnxVirenState, 0x1000 / 4),
        VMSTATE_UINT32(status, PnxVirenState),
        VMSTATE_UINT32(enable, PnxVirenState),
        VMSTATE_BOOL(busy, PnxVirenState),
        VMSTATE_END_OF_LIST()
    }
};

static void viren_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = viren_realize;
    dc->vmsd = &vmstate_viren;
}

static const TypeInfo viren_info = {
    .name = TYPE_PNX_VIREN,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxVirenState),
    .class_init = viren_class_init,
};

static void pnx_viren_register_types(void)
{
    type_register_static(&viren_info);
}

type_init(pnx_viren_register_types)
