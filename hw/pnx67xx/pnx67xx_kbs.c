/*
 * PNX67xx KBS keypad (0xC3106000, INTC source 16)
 *
 * 8x8 key matrix as used by the SGH-T379 (front buttons + QWERTY keypad):
 * +0x00 debounce, +0x04 state, +0x08 interrupt status (bit 0 = key event pending, write 1 to acknowledge),
 * +0x14 matrix dimension, +0x40 + 4*row one byte per row (bit = column,
 * 1 = pressed).  The interrupt is raised on every press and release and
 * stays up until acknowledged.  Everything else is read-back storage.
 *
 * Host keys are mapped with the matrix of the Linux port's device tree.
 * Pressing a key while the slider is closed still physically reaches the matrix, but the
 * stock OS ignores QWERTY keys until the slider is open (gpio slider-open).
 *
 * Copyright (c) 2026.  GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "ui/input.h"
#include "hw/pnx67xx/pnx67xx.h"

#define KBS_IT   0x08

OBJECT_DECLARE_SIMPLE_TYPE(PnxKbsState, PNX_KBS)

struct PnxKbsState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq card;              /* pulsed by host key F11: insert / remove the SD card */
    qemu_irq chg_main;          /* host key F10: plug / unplug the mains charger */
    qemu_irq chg_usb;           /* host key F8: plug / unplug the USB cable */
    qemu_irq headset;           /* pulsed by host key F7: plug / unplug the headset */
    qemu_irq slider;            /* pulsed by host key F12: toggle the slider sensor */
    QemuInputHandlerState *hs;
    uint8_t row[8];
    bool pending;
    uint32_t reg[0x100 / 4];
};

#define K(r, c) (((r) << 3) | (c))
/* Linux key code of the host key -> matrix position (row, column).  The codes
 * are those of the Linux port's device tree, except the keys a PC keyboard
 * lacks: '#' = keypad '/', OK (joystick centre) = keypad Enter or Home, mail = F6, send = F9, globe = F7. */
static const struct { uint16_t code; uint8_t pos; } kbs_map[] = {
    { 55, K(0,0) },
    { 11, K(0,1) },
    { 98, K(0,2) },
    { 10, K(0,3) },
    { 16, K(0,4) },
    { 23, K(0,5) },
    { 34, K(0,6) },
    { 46, K(0,7) },
    { 8, K(1,0) },
    { 9, K(1,1) },
    { 96, K(1,2) },
    { 102, K(1,2) },            // alias: Home = centre press
    { 59, K(1,3) },
    { 17, K(1,4) },
    { 24, K(1,5) },
    { 35, K(1,6) },
    { 47, K(1,7) },
    { 5, K(2,0) },
    { 6, K(2,1) },
    { 1, K(2,2) },
    { 60, K(2,3) },
    { 18, K(2,4) },
    { 25, K(2,5) },
    { 36, K(2,6) },
    { 48, K(2,7) },
    { 2, K(3,0) },
    { 3, K(3,1) },
    { 64, K(3,2) },
    { 14, K(3,3) },
    { 19, K(3,4) },
    { 30, K(3,5) },
    { 37, K(3,6) },
    { 49, K(3,7) },
    { 4, K(4,0) },
    { 7, K(4,1) },
    { 67, K(4,2) },
    { 52, K(4,3) },
    { 20, K(4,4) },
    { 31, K(4,5) },
    { 38, K(4,6) },
    { 50, K(4,7) },
    { 28, K(5,1) },
    { 51, K(5,2) },
    { 105, K(5,3) },
    { 21, K(5,4) },
    { 32, K(5,5) },
    { 44, K(5,6) },
    { 56, K(5,7) },
    { 62, K(6,1) },
    { 63, K(6,2) },
    { 106, K(6,3) },
    { 22, K(6,4) },
    { 33, K(6,5) },
    { 45, K(6,6) },
    { 65, K(6,7) },
    { 61, K(7,1) },
    { 42, K(7,2) },
    { 103, K(7,3) },
    { 108, K(7,4) },
    { 53, K(7,5) },
    { 100, K(7,6) },
    { 57, K(7,7) },
};

static void kbs_update(PnxKbsState *s)
{
    qemu_set_irq(s->irq, s->pending);
}

static uint64_t kbs_read(void *opaque, hwaddr off, unsigned size)
{
    PnxKbsState *s = opaque;

    if (off >= 0x40 && off < 0x60 && size <= 4) {
        return s->row[(off - 0x40) >> 2];
    }
    if ((off & ~3) == KBS_IT) {
        /* KBS_IT.IRQN is active low: 1 = idle (reset value), 0 = key interrupt pending */
        return (uint32_t)!s->pending >> ((off & 3) * 8);
    }
    return s->reg[(off & 0xfc) >> 2] >> ((off & 3) * 8);
}

static void kbs_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    PnxKbsState *s = opaque;

    if (off >= 0x40 && off < 0x60) {
        return;                         // key state is read-only
    }
    if ((off & ~3) == KBS_IT) {
        if (val & 1) {
            s->pending = false;
            kbs_update(s);
        }
        return;
    }
    if (size == 4) {
        s->reg[(off & 0xfc) >> 2] = val;
    } else {
        uint32_t sh = (off & 3) * 8, m = (size == 1 ? 0xffu : 0xffffu) << sh;

        s->reg[(off & 0xfc) >> 2] = (s->reg[(off & 0xfc) >> 2] & ~m) | ((val << sh) & m);
    }
}

static const MemoryRegionOps kbs_ops = {
    .read = kbs_read, .write = kbs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1, .valid.max_access_size = 4,
};

static void kbs_key(DeviceState *dev, QemuConsole *src, QemuInputEvent *evt)
{
    PnxKbsState *s = PNX_KBS(dev);
    int i;

    if (evt->key.key == 87) {           /* F11: insert / remove the SD card */
        if (evt->key.down) {
            qemu_irq_pulse(s->card);
        }
        return;
    }
    if (evt->key.key == 68 || evt->key.key == 66) {
        if (evt->key.down) {
            qemu_irq_pulse(evt->key.key == 68 ? s->chg_main : s->chg_usb);
        }
        return;
    }
    if (evt->key.key == 65) {           /* F7: plug / unplug the headset */
        if (evt->key.down) {
            qemu_irq_pulse(s->headset);
        }
        return;
    }
    if (evt->key.key == 88) {           /* F12: slide the phone open / closed */
        if (evt->key.down) {
            qemu_irq_pulse(s->slider);
        }
        return;
    }
    for (i = 0; i < ARRAY_SIZE(kbs_map); i++) {
        if (kbs_map[i].code == evt->key.key) {
            uint8_t r = kbs_map[i].pos >> 3, bit = 1u << (kbs_map[i].pos & 7);

            if (evt->key.down) {
                s->row[r] |= bit;
            } else {
                s->row[r] &= ~bit;
            }
            s->reg[1] = !!(s->row[0] | s->row[1] | s->row[2] | s->row[3] |
                           s->row[4] | s->row[5] | s->row[6] | s->row[7]);
            s->pending = true;
            kbs_update(s);
            return;
        }
    }
}

static const QemuInputHandler kbs_handler = {
    .name = "pnx67xx-kbs", .mask = INPUT_EVENT_MASK_KEY, .event = kbs_key,
};

static const VMStateDescription vmstate_kbs = {
    .name = "pnx67xx-kbs", .version_id = 1, .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(row, PnxKbsState, 8),
        VMSTATE_BOOL(pending, PnxKbsState),
        VMSTATE_UINT32_ARRAY(reg, PnxKbsState, 0x40),
        VMSTATE_END_OF_LIST()
    }
};

static void kbs_realize(DeviceState *dev, Error **errp)
{
    PnxKbsState *s = PNX_KBS(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &kbs_ops, s, "pnx-kbs", 0x400);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
    qdev_init_gpio_out_named(DEVICE(s), &s->slider, "slider", 1);
    qdev_init_gpio_out_named(DEVICE(s), &s->card, "card", 1);
    qdev_init_gpio_out_named(DEVICE(s), &s->headset, "headset", 1);
    qdev_init_gpio_out_named(DEVICE(s), &s->chg_main, "charger-main", 1);
    qdev_init_gpio_out_named(DEVICE(s), &s->chg_usb, "charger-usb", 1);
    s->hs = qemu_input_handler_register(dev, &kbs_handler);
}

static void kbs_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = kbs_realize;
    dc->vmsd = &vmstate_kbs;
}

static const TypeInfo kbs_info = {
    .name = TYPE_PNX_KBS, .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxKbsState), .class_init = kbs_class_init,
};

static void kbs_register_types(void) { type_register_static(&kbs_info); }
type_init(kbs_register_types)
