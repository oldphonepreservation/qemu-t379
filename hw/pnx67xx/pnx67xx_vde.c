/*
 * PNX67xx Video Display Engine with a DCS-style 240x320 panel.
 *
 * +00 ctrl (bit1 = soft reset, self clearing; bit0 = start transfer)
 * +04 conf, +08 CONFD0, +14 descriptor pointer, +1C status (bit0 done,
 * bits1-2 error), +28 interrupt ack.  Transfers complete immediately.
 * A one-descriptor chain is executed per start: desc[0] = cmd << 24 |
 * (len >> 11) << 14 | (len & 0x7ff) << 3, desc[1] = data address, desc[2] =
 * format, desc[3] = flags.  The panel keeps a GRAM (CASET 2A / PASET 2B /
 * RAMWR 2C, RGB565) that is shown on a graphic console; 2-D transfers read
 * their lines with the source pitch (d[2] >> 4); MADCTL (36) bit 3
 * swaps red/blue, bit 5 (MV) exchanges rows and columns of incoming pixels.
 * The GRAM is the physical portrait panel; while the slider is open (A14,
 * qdev gpio "slider") it is shown turned 90 degrees counter-clockwise.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "hw/pnx67xx/pnx67xx.h"
#include "system/address-spaces.h"
#include "ui/console.h"
#include "ui/pixel_ops.h"

#define PANEL_W 240
#define PANEL_H 320

OBJECT_DECLARE_SIMPLE_TYPE(PnxVdeState, PNX_VDE)

struct PnxVdeState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t regs[0x1000 / 4];

    QemuConsole *con;
    uint16_t gram[PANEL_H][PANEL_W];
    uint16_t caset[2], paset[2];
    uint8_t madctl;
    uint8_t pixfmt;
    bool display_on;
    unsigned cx, cy;            // RAMWR cursor
    bool dirty;
    bool slider_open;           // is the phone slid open? rotate the screen
    bool vibrating;             // is the vibration motor supposed to be on? lightly "shake" the X axis like MSN nudge
    unsigned vib_phase;
    int64_t vib_until_ms;       // a short buzz is stretched so it can be seen (host time)
    int shown_w, shown_h;
    qemu_irq irq;
    QEMUTimer *done_timer;      // transfer-complete delay
    bool busy;
};

static void vde_panel_cmd(PnxVdeState *s, uint8_t cmd, const uint8_t *d,
                          uint32_t len)
{
    switch (cmd) {
    case 0x2a:
        if (len >= 4) {
            s->caset[0] = d[0] << 8 | d[1];
            s->caset[1] = d[2] << 8 | d[3];
        }
        s->cx = s->caset[0];
        break;
    case 0x2b:
        if (len >= 4) {
            s->paset[0] = d[0] << 8 | d[1];
            s->paset[1] = d[2] << 8 | d[3];
        }
        s->cy = s->paset[0];
        break;
    case 0x36:
        if (len >= 1) {
            s->madctl = d[0];
            s->dirty = true;
        }
        break;
    case 0x3a:
        if (len >= 1) {
            s->pixfmt = d[0];
        }
        break;
    case 0x28:
        s->display_on = false;
        s->dirty = true;
        break;
    case 0x29:
        s->display_on = true;
        s->dirty = true;
        break;
    case 0x01:
        memset(s->gram, 0, sizeof(s->gram));
        s->dirty = true;
        break;
    default:
        break;
    }
}

static void vde_panel_pixels(PnxVdeState *s, const uint8_t *d, uint32_t len)
{
    uint32_t i;
    bool mv = s->madctl & 0x20;

    for (i = 0; i + 1 < len; i += 2) {
        uint16_t px = d[i] | d[i + 1] << 8;

        if (mv) {
            /*
             * Row/column exchange (MV): the window is 320 columns by 240 rows
             * and lands transposed in the 240x320 GRAM.  The mapping is the
             * one that puts a landscape frame where the stock OS's own
             * pre-rotated frame lands (shown turned 90 degrees
             * counter-clockwise while the slider is open); MADCTL 0x28 is the
             * upright setting on the phone.
             */
            if (s->cy < PANEL_W && s->cx < PANEL_H) {
                unsigned x = (s->madctl & 0x40) ? PANEL_H - 1 - s->cx : s->cx;
                unsigned y = (s->madctl & 0x80) ? s->cy : PANEL_W - 1 - s->cy;

                s->gram[x][y] = px;
            }
        } else if (s->cy < PANEL_H && s->cx < PANEL_W) {
            /* Linux (MADCTL 0x48) is upright with the plain mapping: MX keeps
             * the columns, MY mirrors the rows */
            unsigned x = (s->madctl & 0x40) ? s->cx : PANEL_W - 1 - s->cx;
            unsigned y = (s->madctl & 0x80) ? PANEL_H - 1 - s->cy : s->cy;

            s->gram[y][x] = px;
        }
        if (s->cx >= s->caset[1]) {
            s->cx = s->caset[0];
            s->cy = s->cy >= s->paset[1] ? s->paset[0] : s->cy + 1;
        } else {
            s->cx++;
        }
    }
    s->dirty = true;
}

static uint32_t vde_run_one(PnxVdeState *s, uint32_t ptr, uint32_t *next)
{
    uint32_t d[4];
    uint32_t len, i, bpl, lines, pitch;
    uint8_t *buf;

    *next = 0;
    if (!ptr) {
        return 0;
    }
    address_space_read(&address_space_memory, ptr,
                       MEMTXATTRS_UNSPECIFIED, d, sizeof(d));
    for (i = 0; i < 4; i++) {
        d[i] = le32_to_cpu(d[i]);
    }
    /* d[3] holds either flags or, in a chain, the next descriptor address */
    if (d[3] >= 0x20000000 && d[3] < 0x28000000) {
        *next = d[3];
    }
    bpl = lines = pitch = 0;
    if (d[2] >> 4) {
        /*
         * 2-D: bytes per line in desc[0] bits 3..13, lines in bits 14..23 and
         * the pitch of the source (d[2] >> 4) between lines: a window update
         * reads only its columns out of a full-width frame buffer.
         */
        bpl = (d[0] >> 3) & 0x7ff;
        lines = (d[0] >> 14) & 0x3ff;
        pitch = d[2] >> 4;
        len = bpl * lines;
    } else {
        len = ((d[0] >> 3) & 0x7ff) | (((d[0] >> 14) & 0x3ff) << 11);
    }
    if (!len || len > 0x100000) {
        vde_panel_cmd(s, d[0] >> 24, NULL, 0);
        return 0;
    }
    buf = g_malloc(len);
    if (pitch && pitch != bpl) {
        for (i = 0; i < lines; i++) {
            address_space_read(&address_space_memory, d[1] + i * pitch,
                               MEMTXATTRS_UNSPECIFIED, buf + i * bpl, bpl);
        }
    } else {
        address_space_read(&address_space_memory, d[1], MEMTXATTRS_UNSPECIFIED,
                           buf, len);
    }
    if ((d[0] >> 24) == 0x2c) {
        s->cx = s->caset[0];
        s->cy = s->paset[0];
        vde_panel_pixels(s, buf, len);
    } else {
        vde_panel_cmd(s, d[0] >> 24, buf, len);
    }
    g_free(buf);
    return len;
}

static uint32_t vde_run_descriptor(PnxVdeState *s)
{
    uint32_t ptr = s->regs[0x14 / 4], next, len = 0;
    int depth;

    for (depth = 0; ptr && depth < 8; depth++) {
        len += vde_run_one(s, ptr, &next);
        ptr = next;
    }
    return len;
}

static bool vde_gfx_update(void *opaque)
{
    PnxVdeState *s = opaque;
    DisplaySurface *surf;
    bool bgr = !(s->madctl & 0x08);   // the real panel shows the bit-3-set data unswapped
    /* Slid open: the phone is held sideways, so the physical portrait panel is shown turned 90
     * degrees counter-clockwise. The stock OS draws its landscape UI pre-rotated for it, Linux
     * writes through MADCTL.MV; both end up in the same place in the GRAM. */
    bool rot = s->slider_open;
    int w = rot ? PANEL_H : PANEL_W, h = rot ? PANEL_W : PANEL_H;
    uint32_t *out;
    int x, y;

    if (w != s->shown_w || h != s->shown_h) {
        qemu_console_resize(s->con, w, h);
        s->shown_w = w;
        s->shown_h = h;
        s->dirty = true;
    }
    bool shake = s->vibrating || qemu_clock_get_ms(QEMU_CLOCK_REALTIME) < s->vib_until_ms;

    if (shake) {
        s->dirty = true;
        s->vib_phase++;
    } else if (s->vib_phase) {
        s->vib_phase = 0;
        s->dirty = true;                /* repaint unshaken */
    }
    if (!s->dirty) {
        return true;
    }
    surf = qemu_console_surface(s->con);
    if (surface_bits_per_pixel(surf) != 32) {
        return true;
    }
    out = surface_data(surf);
    for (y = 0; y < h; y++) {
        for (x = 0; x < w; x++) {
            int sx = x + (shake ? ((s->vib_phase & 1) ? 4 : -4) : 0);
            uint16_t px;
            unsigned r, g, b;

            if (sx < 0 || sx >= w) {
                out[y * (surface_stride(surf) / 4) + x] = rgb_to_pixel32(0, 0, 0);
                continue;
            }
            px = rot ? s->gram[sx][PANEL_W - 1 - y] : s->gram[y][sx];
            r = (px >> 11) & 31; g = (px >> 5) & 63; b = px & 31;

            if (bgr) {
                unsigned t = r;
                r = b;
                b = t;
            }
            out[y * (surface_stride(surf) / 4) + x] = s->display_on || true ?
                rgb_to_pixel32(r << 3 | r >> 2, g << 2 | g >> 4,
                               b << 3 | b >> 2) : 0;
        }
    }
    s->dirty = false;
    qemu_console_update(s->con, 0, 0, w, h);
    return true;
}

static void vde_slider_set(void *opaque, int n, int level)
{
    PnxVdeState *s = opaque;

    s->slider_open = !!level;
    s->dirty = true;
}

static void vde_vibrator_set(void *opaque, int n, int level)
{
    PnxVdeState *s = opaque;

    s->vibrating = !!level;
    if (level) {
        s->vib_until_ms = qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 300;
    }
    s->dirty = true;
}

static void vde_gfx_invalidate(void *opaque)
{
    PnxVdeState *s = opaque;

    s->dirty = true;
}

static const GraphicHwOps vde_gfx_ops = {
    .invalidate = vde_gfx_invalidate,
    .gfx_update = vde_gfx_update,
};

static uint64_t vde_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxVdeState *s = opaque;
    uint32_t v = s->regs[addr / 4];

    if (addr == 0x1c) {
        v = s->busy ? 0 : 1;    // bit0 done, no error
    }
    return v;
}

static void vde_done(void *opaque)
{
    PnxVdeState *s = opaque;

    s->busy = false;
    qemu_set_irq(s->irq, 1);        // transfer-done interrupt
}

static void vde_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxVdeState *s = opaque;

    if (addr == 0x00) {
        val &= ~2u;             // reset completes instantly
    }
    s->regs[addr / 4] = val;
    if (addr == 0x28) {
        qemu_set_irq(s->irq, 0);        // status write-back acknowledges the IRQ
    }
    if (addr == 0x00 && (val & 1)) {
        uint32_t len = vde_run_descriptor(s);

        /* the bus takes time to clock the data out: status stays busy and
         * the transfer-done interrupt (PNX source 39) comes afterwards */
        s->busy = true;
        timer_mod(s->done_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  20000 + (int64_t)len * 25);
    }
}

static const MemoryRegionOps vde_ops = {
    .read = vde_read,
    .write = vde_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void vde_realize(DeviceState *dev, Error **errp)
{
    PnxVdeState *s = PNX_VDE(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &vde_ops, s, "pnx-vde",
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    qdev_init_gpio_in_named(dev, vde_slider_set, "slider", 1);
    qdev_init_gpio_in_named(dev, vde_vibrator_set, "vibrator", 1);
    s->done_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vde_done, s);
    s->con = qemu_graphic_console_create(dev, 0, &vde_gfx_ops, s);
    s->display_on = true;
    s->madctl = 0x48;
    s->caset[1] = PANEL_W - 1;
    s->paset[1] = PANEL_H - 1;
    qemu_console_resize(s->con, PANEL_W, PANEL_H);
    s->shown_w = PANEL_W;
    s->shown_h = PANEL_H;
}

static int vde_post_load(void *opaque, int version_id)
{
    PnxVdeState *s = opaque;

    s->dirty = true;                    /* repaint the console from GRAM */
    return 0;
}

static const VMStateDescription vmstate_vde = {
    .name = TYPE_PNX_VDE,
    .version_id = 2,
    .minimum_version_id = 2,
    .post_load = vde_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, PnxVdeState, 0x1000 / 4),
        VMSTATE_UINT16_2DARRAY(gram, PnxVdeState, PANEL_H, PANEL_W),
        VMSTATE_UINT16_ARRAY(caset, PnxVdeState, 2),
        VMSTATE_UINT16_ARRAY(paset, PnxVdeState, 2),
        VMSTATE_UINT8(madctl, PnxVdeState),
        VMSTATE_UINT8(pixfmt, PnxVdeState),
        VMSTATE_BOOL(display_on, PnxVdeState),
        VMSTATE_UINT32(cx, PnxVdeState),
        VMSTATE_UINT32(cy, PnxVdeState),
        VMSTATE_BOOL(slider_open, PnxVdeState),
        VMSTATE_BOOL(busy, PnxVdeState),
        VMSTATE_TIMER_PTR(done_timer, PnxVdeState),
        VMSTATE_END_OF_LIST()
    }
};

static void vde_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = vde_realize;
    dc->vmsd = &vmstate_vde;
}

static const TypeInfo vde_info = {
    .name = TYPE_PNX_VDE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxVdeState),
    .class_init = vde_class_init,
};

static void pnx_vde_register_types(void)
{
    type_register_static(&vde_info);
}

type_init(pnx_vde_register_types)
