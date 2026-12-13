/*
 * PNX67xx camera / ISP / JPEG engine (0xC2800000). Not yet functional as a camera!
 *
 * Register layout is taken from register dumps of a real phone with the
 * camera app open.  There is no sensor behind it: when the firmware arms the
 * preview DMA bank (descriptor at +0x1400, buffer addresses at +0x1408 / +0x141c)
 * a timer DMAs a synthetic NV12 test pattern into the buffers and raises the
 * DMA-done status bit (+0x1500 bit 3), then the interrupt. 
 * This NV12 test pattern does not visibly make it through to the stock OS, though.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_PNX_CAM "pnx67xx-cam"
OBJECT_DECLARE_SIMPLE_TYPE(PnxCamState, PNX_CAM)

#define CAM_SIZE   0x4000
#define R_DMA_ST   (0x1500 / 4)
#define R_DMA_ACK  (0x1504 / 4)
#define R_BANK0    (0x1400 / 4)
#define FRAME_MS   66
#define N_ST 4
static const uint16_t st_off[N_ST]  = { 0x1500, 0x5c4, 0x1884, 0x1870 };
static const uint16_t ack_off[N_ST] = { 0x1504, 0x5c8, 0x1888, 0x1874 };
#define W 320
#define H 240

struct PnxCamState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[CAM_SIZE / 4];
    QEMUTimer *timer;
    uint32_t frame;
    uint32_t fbits[4];          /* status bits raised on every frame (tuning) */
    bool log;
};

static void cam_update_irq(PnxCamState *s)
{
    uint32_t any = s->regs[R_DMA_ST] & ~1u;
    int i;

    for (i = 1; i < N_ST; i++) {
        any |= s->regs[st_off[i] / 4];
    }
    qemu_set_irq(s->irq, any != 0);
}

static void cam_frame(PnxCamState *s)
{
    uint32_t ya = s->regs[R_BANK0 + 2], yn = s->regs[R_BANK0 + 3];
    uint32_t uva = s->regs[R_BANK0 + 7], uvn = s->regs[R_BANK0 + 8];
    uint8_t *buf;
    uint32_t x, y;

    if (ya && yn == W * H) {
        buf = g_malloc(yn);
        for (y = 0; y < H; y++) {
            for (x = 0; x < W; x++) {
                uint32_t bar = ((x + s->frame * 4) / 40) & 7;
                buf[y * W + x] = 16 + bar * 28 + (y * 20 / H);
            }
        }
        address_space_write(&address_space_memory, ya, MEMTXATTRS_UNSPECIFIED, buf, yn);
        g_free(buf);
    }
    if (uva && uvn == W * H / 2) {
        buf = g_malloc(uvn);
        for (y = 0; y < H / 2; y++) {
            for (x = 0; x < W / 2; x++) {
                uint32_t bar = ((x * 2 + s->frame * 4) / 40) & 7;
                buf[y * W + x * 2] = 128 + ((bar * 37) & 0x7f) - 64;      /* U */
                buf[y * W + x * 2 + 1] = 128 + ((bar * 53) & 0x7f) - 64;  /* V */
            }
        }
        address_space_write(&address_space_memory, uva, MEMTXATTRS_UNSPECIFIED, buf, uvn);
        g_free(buf);
    }
    s->frame++;
}

static void cam_tick(void *opaque)
{
    PnxCamState *s = opaque;

    if (s->regs[R_BANK0 + 2]) {
        cam_frame(s);
        for (int i = 0; i < N_ST; i++) {
            s->regs[st_off[i] / 4] |= s->fbits[i];
        }
        cam_update_irq(s);
    }
    timer_mod(s->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + FRAME_MS);
}

static uint64_t cam_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxCamState *s = opaque;
    uint32_t v = s->regs[addr / 4];

    for (int i = 0; i < N_ST; i++) {
        if (addr == ack_off[i]) {
            v = 0;
        }
    }
    if (s->log) {
        qemu_log_mask(LOG_UNIMP, "pnx-cam: read 0x%03x -> 0x%x\n", (unsigned)addr, v);
    }
    return v;
}

static void cam_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxCamState *s = opaque;
    unsigned i = addr / 4;

    if (s->log) {
        qemu_log_mask(LOG_UNIMP, "pnx-cam: write 0x%03x <- 0x%x\n", (unsigned)addr, (uint32_t)val);
    }
    for (int k = 0; k < N_ST; k++) {            /* write-1-to-clear status registers */
        if (addr == ack_off[k]) {
            s->regs[st_off[k] / 4] &= ~(uint32_t)val;
            if (k == 0) {
                s->regs[R_DMA_ST] |= 1;
            }
            cam_update_irq(s);
            return;
        }
    }
    s->regs[i] = val;
    if (i == R_BANK0 + 2 && val && !timer_pending(s->timer)) {
        timer_mod(s->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + FRAME_MS);
    }
}

static const MemoryRegionOps cam_ops = {
    .read = cam_read,
    .write = cam_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void cam_realize(DeviceState *dev, Error **errp)
{
    PnxCamState *s = PNX_CAM(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &cam_ops, s, "pnx-cam", CAM_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    s->timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, cam_tick, s);
}

static void cam_reset(DeviceState *dev)
{
    PnxCamState *s = PNX_CAM(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_DMA_ST] = 1;
    s->frame = 0;
    timer_del(s->timer);
    cam_update_irq(s);
}

static const VMStateDescription vmstate_cam = {
    .name = TYPE_PNX_CAM,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, PnxCamState, CAM_SIZE / 4),
        VMSTATE_UINT32(frame, PnxCamState),
        VMSTATE_TIMER_PTR(timer, PnxCamState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property cam_props[] = {
    DEFINE_PROP_BOOL("log", PnxCamState, log, false),
    DEFINE_PROP_UINT32("frame-bits0", PnxCamState, fbits[0], 8),   /* +0x1500 DMA status */
    DEFINE_PROP_UINT32("frame-bits1", PnxCamState, fbits[1], 0),   /* +0x05c4 */
    DEFINE_PROP_UINT32("frame-bits2", PnxCamState, fbits[2], 0),   /* +0x1884 */
    DEFINE_PROP_UINT32("frame-bits3", PnxCamState, fbits[3], 0),   /* +0x1870 */
};

static void cam_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = cam_realize;
    device_class_set_legacy_reset(dc, cam_reset);
    dc->vmsd = &vmstate_cam;
    device_class_set_props(dc, cam_props);
}

static const TypeInfo cam_info = {
    .name = TYPE_PNX_CAM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxCamState),
    .class_init = cam_class_init,
};

static void cam_register_types(void)
{
    type_register_static(&cam_info);
}
type_init(cam_register_types)
