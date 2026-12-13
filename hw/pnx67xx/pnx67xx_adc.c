/*
 * PNX67xx A/D converter (0xC320A000, INTC source 13)
 *
 * The stock OS's "ha2d1" layer drives a converter whose channel block sits at
 * +0x80: +0x04 control (bit 6 starts conversion set A, bit 14 set B), +0x2c
 * interrupt/channel enables (bit 0 = A, bit 1 = B), +0x34 mode, +0x38 status
 * (bit 0 = set A done, bit 1 = set B done, bit 2 = overrun), result halfwords
 * at +0x0c/+0x10 (set B) and +0x14..+0x28 (set A).  A conversion completes
 * after a short delay, sets the done flag and raises the interrupt; the
 * driver's stop routine clears the start bit, which drops the done flag.
 * The rest of the bank (+0x100..) holds 10-bit samples, kept as read-back
 * storage with the values captured from the phone at idle.
 *
 * Copyright (c) 2026.  GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "hw/pnx67xx/pnx67xx.h"
#include "qapi/visitor.h"

#define ADC_CH      0x80
#define ADC_CTRL    (ADC_CH + 0x04)
#define ADC_EN      (ADC_CH + 0x2c)
#define ADC_STATUS  (ADC_CH + 0x38)
#define ADC_NS      50000

OBJECT_DECLARE_SIMPLE_TYPE(PnxAdcState, PNX_ADC)

struct PnxAdcState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer[2];
    uint8_t mem[0x1000];
};

static const uint32_t adc_idle[0x240 / 4] = {
    0x0292, 0x2100, 0xff00, 0x0000, 0x0043, 0x0000, 0x02a3, 0x0210,
    0x0000, 0x0000, 0x604d, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x8000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0012, 0x0000, 0x021e, 0x0819, 0x0000,
    0x0000, 0x400a, 0x0178, 0x0000, 0x0000, 0x03a2, 0x0000, 0x0203,
    0x0000, 0x0000, 0x0000, 0x0002, 0x0000, 0x0003, 0x4510, 0x0841,
    0x08e3, 0x003e, 0x0560, 0x0f00, 0x0000, 0x0291, 0x0330, 0x0299,
    0x03f0, 0x0000, 0x0000, 0x0000, 0x0010, 0x0000, 0x0000, 0x0000,
    0x0232, 0x00a3, 0x00b0, 0x0021, 0x02b2, 0x01c9, 0x0051, 0x00d4,
    0x0207, 0x0006, 0x0064, 0x009d, 0x0072, 0x0284, 0x0134, 0x0381,
    0x0277, 0x0116, 0x0128, 0x0066, 0x0038, 0x0375, 0x0018, 0x026b,
    0x00d8, 0x010c, 0x00e0, 0x0044, 0x0145, 0x0344, 0x0002, 0x00c5,
    0x024c, 0x0113, 0x0038, 0x0002, 0x0022, 0x0380, 0x007c, 0x0070,
    0x0350, 0x01ca, 0x03d7, 0x011c, 0x0205, 0x0084, 0x0180, 0x00f1,
    0x028c, 0x00ad, 0x000c, 0x0000, 0x0201, 0x02a8, 0x001b, 0x0204,
    0x0026, 0x00a9, 0x02aa, 0x03ee, 0x00c1, 0x0026, 0x018b, 0x0223,
    0x00c6, 0x0372, 0x0142, 0x0096, 0x0100, 0x02a1, 0x0010, 0x0291,
    0x00cb, 0x02ac, 0x02c0, 0x011b, 0x0008, 0x0008, 0x0081, 0x01e1
};

static uint32_t adc_get16(PnxAdcState *s, unsigned off)
{
    return lduw_le_p(s->mem + off);
}

static void adc_update(PnxAdcState *s)
{
    uint32_t st = adc_get16(s, ADC_STATUS) & 3, en = adc_get16(s, ADC_EN) & 3;

    qemu_set_irq(s->irq, !!(st & en));
}

static void adc_done(PnxAdcState *s, int set)
{
    stw_le_p(s->mem + ADC_STATUS, adc_get16(s, ADC_STATUS) | (1u << set));
    adc_update(s);
}

static void adc_done0(void *o) { adc_done(o, 0); }
static void adc_done1(void *o) { adc_done(o, 1); }

static void adc_start_stop(PnxAdcState *s, uint32_t old)
{
    static const unsigned bit[2] = { 6, 14 };
    uint32_t cur = adc_get16(s, ADC_CTRL), en = adc_get16(s, ADC_EN);
    int i;

    for (i = 0; i < 2; i++) {
        bool was = old & (1u << bit[i]), now = cur & (1u << bit[i]);

        if (now && !was && (en & (1u << i))) {
            timer_mod(s->timer[i], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ADC_NS);
        } else if (!now && was) {
            timer_del(s->timer[i]);
            stw_le_p(s->mem + ADC_STATUS, adc_get16(s, ADC_STATUS) & ~(1u << i));
        }
    }
    adc_update(s);
}

static uint64_t adc_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxAdcState *s = opaque;
    uint64_t v = 0;

    memcpy(&v, s->mem + addr, size);
    return le64_to_cpu(v);
}

static void adc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxAdcState *s = opaque;
    uint32_t old = adc_get16(s, ADC_CTRL);

    val = cpu_to_le64(val);
    memcpy(s->mem + addr, &val, size);
    if (addr <= ADC_CTRL + 1 && addr + size > ADC_CTRL) {
        adc_start_stop(s, old);
    } else if (addr <= ADC_EN + 1 && addr + size > ADC_EN) {
        adc_update(s);
    }
}

static const MemoryRegionOps adc_ops = {
    .read = adc_read,
    .write = adc_write,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void adc_reset(DeviceState *dev)
{
    PnxAdcState *s = PNX_ADC(dev);

    timer_del(s->timer[0]);
    timer_del(s->timer[1]);
    memset(s->mem, 0, sizeof(s->mem));
    memcpy(s->mem, adc_idle, sizeof(adc_idle));
    adc_update(s);
}

static int adc_post_load(void *opaque, int version_id)
{
    PnxAdcState *s = opaque;
    uint32_t ctrl = adc_get16(s, ADC_CTRL), st = adc_get16(s, ADC_STATUS);
    int i;

    for (i = 0; i < 2; i++) {
        if ((ctrl & (1u << (i ? 14 : 6))) && !(st & (1u << i))) {
            timer_mod(s->timer[i], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ADC_NS);
        }
    }
    adc_update(s);
    return 0;
}

static const VMStateDescription vmstate_adc = {
    .name = "pnx67xx-adc",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = adc_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(mem, PnxAdcState, 0x1000),
        VMSTATE_END_OF_LIST()
    }
};

static void adc_realize(DeviceState *dev, Error **errp)
{
    PnxAdcState *s = PNX_ADC(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &adc_ops, s, "pnx-adc", 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
    s->timer[0] = timer_new_ns(QEMU_CLOCK_VIRTUAL, adc_done0, s);
    s->timer[1] = timer_new_ns(QEMU_CLOCK_VIRTUAL, adc_done1, s);
}

static void adc_get_vbat(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    uint32_t val = adc_get16(PNX_ADC(obj), 0x94);

    visit_type_uint32(v, name, &val, errp);
}

static void adc_set_vbat(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    uint32_t val;

    if (visit_type_uint32(v, name, &val, errp)) {
        stw_le_p(PNX_ADC(obj)->mem + 0x94, val & 0x3ff);
    }
}

/* "battery-mv": battery voltage in millivolts; the stock OS converts the raw sample
 * (offset 0x94) with about 4.1 mV per count (raw 930 -> 3815 mV, *#0228#) */
static void adc_get_mv(Object *obj, Visitor *v, const char *name,
                       void *opaque, Error **errp)
{
    uint32_t val = adc_get16(PNX_ADC(obj), 0x94) * 41 / 10;

    visit_type_uint32(v, name, &val, errp);
}

static void adc_set_mv(Object *obj, Visitor *v, const char *name,
                       void *opaque, Error **errp)
{
    uint32_t val;

    if (visit_type_uint32(v, name, &val, errp)) {
        stw_le_p(PNX_ADC(obj)->mem + 0x94, MIN(val * 10 / 41, 0x3ff));
    }
}

/* "sample": (offset << 16) | value writes one 10-bit result halfword (battery ID, temperature ...) */
static void adc_set_sample(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    uint32_t val;

    if (visit_type_uint32(v, name, &val, errp) && (val >> 16) >= 0x80 && (val >> 16) < 0x100) {
        stw_le_p(PNX_ADC(obj)->mem + (val >> 16), val & 0x3ff);
    }
}

static void adc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    object_class_property_add(klass, "vbat", "uint32", NULL, adc_get_vbat,
                              adc_set_vbat, NULL, NULL);
    object_class_property_add(klass, "battery-mv", "uint32", NULL, adc_get_mv,
                              adc_set_mv, NULL, NULL);
    object_class_property_add(klass, "sample", "uint32", NULL, NULL,
                              adc_set_sample, NULL, NULL);

    dc->realize = adc_realize;
    device_class_set_legacy_reset(dc, adc_reset);
    dc->vmsd = &vmstate_adc;
}

static const TypeInfo adc_info = {
    .name = TYPE_PNX_ADC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxAdcState),
    .class_init = adc_class_init,
};

static void adc_register_types(void)
{
    type_register_static(&adc_info);
}

type_init(adc_register_types)
