/*
 * PNX67xx GPIO banks A..F (0xC3104000, 0x200 per bank) and the EXTINT
 * external interrupt block (0xC3105000).
 *
 * Bank registers: +0x00 PINS (read), +0x04 DATA (output latch), +0x08 DIR
 * (1 = output).  Pin value = (DATA & DIR) | (input & ~DIR).  Every pin is a
 * qdev gpio-in ("in") for outside drivers and a gpio-out ("pin") that
 * follows the resulting pin value.
 *
 * EXTINT: CFG(n) at 4n (bits 7:6 mode: 1 = edge, 3 = dual edge; bit 2
 * polarity, 0 = falling), ENABLE3 at 0x68, STATUS at 0x6c (write 0 to clear).
 * The block raises INTC source n (1..3) while STATUS & ENABLEn is non-zero.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "hw/core/qdev-properties.h"
#include "hw/pnx67xx/pnx67xx.h"

/* ----------------------------------------------------------------- GPIO */
OBJECT_DECLARE_SIMPLE_TYPE(PnxGpioState, PNX_GPIO)

#define GPIO_BANKS 6

struct PnxGpioState {
    SysBusDevice parent_obj;
    bool slider_open;           /* property: slider sensor reads "open" at reset */
    bool card_present;          /* property: SD card inserted (A15 low) at reset */
    bool card_at_boot;          /* property: honour card-present at reset (else start with the slot empty) */
    MemoryRegion iomem;
    qemu_irq pin_out[PNX_GPIO_PINS];
    uint32_t in[GPIO_BANKS];
    uint32_t data[GPIO_BANKS];
    uint32_t dir[GPIO_BANKS];
    uint32_t last[GPIO_BANKS];
    bool synced;                /* card-detect level pushed to EXTINT since reset */
    uint32_t other[0x1000 / 4];
};

/* input levels the phone showed at idle (gpiowatch baseline, card absent) */
static const uint32_t gpio_in_default[GPIO_BANKS] = {
    0xC200AFA7, 0x00008F63, 0x00F83F00, 0xA17C8001, 0xBF7FFFFF, 0x0007FBC7,
};

static uint32_t gpio_pins(PnxGpioState *s, int b)
{
    return (s->data[b] & s->dir[b]) | (s->in[b] & ~s->dir[b]);
}

static void gpio_propagate(PnxGpioState *s, int b)
{
    uint32_t now = gpio_pins(s, b);
    uint32_t chg = now ^ s->last[b];
    int i;

    for (i = 0; chg && i < 32; i++) {
        if (chg & (1u << i)) {
            qemu_set_irq(s->pin_out[b * 32 + i], (now >> i) & 1);
        }
    }
    s->last[b] = now;
}

static void gpio_set_in(void *opaque, int n, int level)
{
    PnxGpioState *s = opaque;
    int b = n / 32, bit = n % 32;

    s->in[b] = (s->in[b] & ~(1u << bit)) | ((uint32_t)!!level << bit);
    gpio_propagate(s, b);
}

/* "slider-toggle" input (driven by the keypad's host key F12): flips the slider sensor, A14 (1 = slid open) */
static void gpio_slider_toggle(void *opaque, int n, int level)
{
    PnxGpioState *s = opaque;

    if (level) {
        s->in[0] ^= 1u << 14;
        gpio_propagate(s, 0);
    }
}

/* "card-toggle" input (host key F11): insert / remove the SD card, card-detect A15 (low = present) */
static void gpio_card_toggle(void *opaque, int n, int level)
{
    PnxGpioState *s = opaque;

    if (level) {
        s->in[0] ^= 1u << 15;
        gpio_propagate(s, 0);
    }
}

/* "headset-toggle" input (host key F7): plug / unplug the headset, jack-detect A13 (low = plugged) */
static void gpio_headset_toggle(void *opaque, int n, int level)
{
    PnxGpioState *s = opaque;

    if (level) {
        s->in[0] ^= 1u << 13;
        gpio_propagate(s, 0);
    }
}

static void gpio_resync_card(PnxGpioState *s);

static uint64_t gpio_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxGpioState *s = opaque;

    int b = addr / 0x200;
    unsigned reg = addr % 0x200;

    if (!s->synced) {
        gpio_resync_card(s);
    }

    if (b < GPIO_BANKS) {
        switch (reg) {
        case 0x00:
            return gpio_pins(s, b);
        case 0x04:
            return s->data[b];
        case 0x08:
            return s->dir[b];
        }
    }
    return s->other[addr / 4];
}

static void gpio_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxGpioState *s = opaque;
    int b = addr / 0x200;
    unsigned reg = addr % 0x200;

    if (b < GPIO_BANKS && (reg == 0x04 || reg == 0x08)) {
        if (reg == 0x04) {
            s->data[b] = val;
        } else {
            s->dir[b] = val;
        }
        gpio_propagate(s, b);
        return;
    }
    s->other[addr / 4] = val;
}

static const MemoryRegionOps gpio_ops = {
    .read = gpio_read,
    .write = gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* Push the card-detect pin (A15) level to whatever listens on it.  The EXTINT
 * model starts with every line low, so without this the first real edge
 * (card inserted / removed at run time) can be taken for "no change".  Called
 * once after the whole machine has been reset. */
static void gpio_resync_card(PnxGpioState *s)
{
    s->synced = true;
    qemu_set_irq(s->pin_out[15], (gpio_pins(s, 0) >> 15) & 1);
}

static void gpio_reset(DeviceState *dev)
{
    PnxGpioState *s = PNX_GPIO(dev);
    int b;

    s->synced = false;
    memcpy(s->in, gpio_in_default, sizeof(s->in));
    if (s->card_present && s->card_at_boot) {
        s->in[0] &= ~(1u << 15);
    }
    if (s->slider_open) {
        s->in[0] |= 1u << 14;   /* slider sensor: GPIO A14 = 1 when slid open */
    }
    memset(s->data, 0, sizeof(s->data));
    memset(s->dir, 0, sizeof(s->dir));
    memset(s->other, 0, sizeof(s->other));
    for (b = 0; b < GPIO_BANKS; b++) {
        s->last[b] = gpio_pins(s, b);
    }
}

static void gpio_realize(DeviceState *dev, Error **errp)
{
    PnxGpioState *s = PNX_GPIO(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &gpio_ops, s, "pnx-gpio",
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    qdev_init_gpio_in_named(dev, gpio_slider_toggle, "slider-toggle", 1);
    qdev_init_gpio_in_named(dev, gpio_card_toggle, "card-toggle", 1);
    qdev_init_gpio_in_named(dev, gpio_headset_toggle, "headset-toggle", 1);
    qdev_init_gpio_in_named(dev, gpio_set_in, "in", PNX_GPIO_PINS);
    qdev_init_gpio_out_named(dev, s->pin_out, "pin", PNX_GPIO_PINS);
}

static const VMStateDescription vmstate_gpio = {
    .name = TYPE_PNX_GPIO,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(synced, PnxGpioState),
        VMSTATE_UINT32_ARRAY(in, PnxGpioState, GPIO_BANKS),
        VMSTATE_UINT32_ARRAY(data, PnxGpioState, GPIO_BANKS),
        VMSTATE_UINT32_ARRAY(dir, PnxGpioState, GPIO_BANKS),
        VMSTATE_UINT32_ARRAY(last, PnxGpioState, GPIO_BANKS),
        VMSTATE_UINT32_ARRAY(other, PnxGpioState, 0x1000 / 4),
        VMSTATE_END_OF_LIST()
    }
};

static const Property gpio_props[] = {
    DEFINE_PROP_BOOL("slider-open", PnxGpioState, slider_open, false),
    DEFINE_PROP_BOOL("card-at-boot", PnxGpioState, card_at_boot, true),
    DEFINE_PROP_BOOL("card-present", PnxGpioState, card_present, false),
};

static void gpio_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_props(dc, gpio_props);
    dc->realize = gpio_realize;
    dc->vmsd = &vmstate_gpio;
    device_class_set_legacy_reset(dc, gpio_reset);
}

static const TypeInfo gpio_info = {
    .name = TYPE_PNX_GPIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxGpioState),
    .class_init = gpio_class_init,
};

/* --------------------------------------------------------------- EXTINT */
OBJECT_DECLARE_SIMPLE_TYPE(PnxExtintState, PNX_EXTINT)

#define EXT_ENABLE1 0x60    /* lines routed to INTC source 1 */
#define EXT_ENABLE2 0x64    /* ... source 2 */
#define EXT_ENABLE3 0x68    /* ... source 3 */
#define EXT_STATUS  0x6c
#define EXT_LEVEL   0x70    /* current level of every line (the stock OS reads it after an edge) */
#define EXT_LINES   32

struct PnxExtintState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;               /* source 3 */
    qemu_irq irq1, irq2;        /* sources 1 and 2 */
    uint32_t cfg[EXT_LINES];
    uint32_t enable1, enable2;
    uint32_t enable3, status;
    uint32_t level;
    uint32_t other[0x100 / 4];
};

static void extint_update(PnxExtintState *s)
{
    qemu_set_irq(s->irq, (s->status & s->enable3) != 0);
    qemu_set_irq(s->irq1, (s->status & s->enable1) != 0);
    qemu_set_irq(s->irq2, (s->status & s->enable2) != 0);
}

static void extint_set_line(void *opaque, int n, int level)
{
    PnxExtintState *s = opaque;
    int old = (s->level >> n) & 1;
    int mode = (s->cfg[n] >> 6) & 3;
    int pol = (s->cfg[n] >> 2) & 1;

    level = !!level;
    s->level = (s->level & ~(1u << n)) | ((uint32_t)level << n);
    if (level == old) {
        return;
    }
    if ((mode == 1 && ((pol && level) || (!pol && !level))) || mode == 3) {
        s->status |= 1u << n;
        extint_update(s);
    }
}

static uint64_t extint_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxExtintState *s = opaque;

    if (addr == EXT_ENABLE1) {
        return s->enable1;
    } else if (addr == EXT_ENABLE2) {
        return s->enable2;
    } else if (addr == EXT_ENABLE3) {
        return s->enable3;
    } else if (addr == EXT_STATUS) {
        return s->status;
    } else if (addr == EXT_LEVEL) {
        return s->level;
    } else if (addr < EXT_ENABLE1) {
        return s->cfg[addr / 4];
    }
    return s->other[addr / 4];
}

static void extint_write(void *opaque, hwaddr addr, uint64_t val,
                         unsigned size)
{
    PnxExtintState *s = opaque;

    if (addr == EXT_ENABLE1) {
        s->enable1 = val;
    } else if (addr == EXT_ENABLE2) {
        s->enable2 = val;
    } else if (addr == EXT_ENABLE3) {
        s->enable3 = val;
    } else if (addr == EXT_STATUS) {
        s->status &= val;
    } else if (addr < EXT_ENABLE1) {
        s->cfg[addr / 4] = val;
    } else {
        s->other[addr / 4] = val;
    }
    extint_update(s);
}

static const MemoryRegionOps extint_ops = {
    .read = extint_read,
    .write = extint_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void extint_reset(DeviceState *dev)
{
    PnxExtintState *s = PNX_EXTINT(dev);

    memset(s->cfg, 0, sizeof(s->cfg));
    memset(s->other, 0, sizeof(s->other));
    s->enable1 = s->enable2 = s->enable3 = s->status = 0;
    /* idle levels: A13 (headset) high, A14 (slider) low, nIRQ (A25) high */
    s->level = (1u << 6) | (1u << 7) | (1u << 21);   /* idle-high inputs (6: USB switch INT#) */
    extint_update(s);
}

static void extint_realize(DeviceState *dev, Error **errp)
{
    PnxExtintState *s = PNX_EXTINT(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &extint_ops, s, "pnx-extint",
                          0x100);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq1);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq2);
    qdev_init_gpio_in(dev, extint_set_line, EXT_LINES);
}

static const VMStateDescription vmstate_extint = {
    .name = TYPE_PNX_EXTINT,
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(cfg, PnxExtintState, EXT_LINES),
        VMSTATE_UINT32_V(enable1, PnxExtintState, 2),
        VMSTATE_UINT32_V(enable2, PnxExtintState, 2),
        VMSTATE_UINT32(enable3, PnxExtintState),
        VMSTATE_UINT32(status, PnxExtintState),
        VMSTATE_UINT32(level, PnxExtintState),
        VMSTATE_UINT32_ARRAY(other, PnxExtintState, 0x100 / 4),
        VMSTATE_END_OF_LIST()
    }
};

static void extint_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = extint_realize;
    dc->vmsd = &vmstate_extint;
    device_class_set_legacy_reset(dc, extint_reset);
}

static const TypeInfo extint_info = {
    .name = TYPE_PNX_EXTINT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxExtintState),
    .class_init = extint_class_init,
};

static void pnx_gpio_register_types(void)
{
    type_register_static(&gpio_info);
    type_register_static(&extint_info);
}
type_init(pnx_gpio_register_types)
