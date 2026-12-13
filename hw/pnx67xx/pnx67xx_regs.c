/*
 * PNX67xx generic logging register file: plain read/write storage with
 * per-device reset values; used for blocks that are not modelled yet.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/visitor.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "hw/pnx67xx/pnx67xx.h"

/* period of the DSP housekeeping tick (the DSP is stubbed; one event per tick) */
#define DSP_TICK_US (32 * 1000)

static void dsp_irq_update(PnxRegsState *port, PnxRegsState *stat);

static uint64_t regs_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxRegsState *s = opaque;
    uint32_t off = s->mirror ? addr & (s->mirror - 1) : addr;
    uint32_t v = s->regs[(off & ~3) / 4] | s->force1[(off & ~3) / 4];

    if (pnx_dfu_loader && s->name && !strcmp(s->name, "sdi") && (off & ~3) == 0x408) {
        /* DDR controller command status: bits 1:0 read clear for one poll after a
         * command is written to +0x400 (executing), then flag completion */
        if (s->sdi_busy) {
            s->sdi_busy = false;
            v &= ~3u;
        } else {
            v |= 3;
        }
    }
    if (s->spi && (off & ~3) == 0x14) {
        v = 0xff;                      // empty SD slot: the bus idles high
    }
    if (s->name && !strncmp(s->name, "dspport", 7) && (off & ~3) == 4) {
        if (s->dsp_id) {
            v = (s->name[7] == '1') ? 0x401 : 0x503;   // port ID
        } else {
            v = s->dsp_mem[s->dsp_bank][s->dsp_rd++ & 0xffff];
        }
    }
    if (s->name && !strcmp(s->name, "d170") && (off & ~3) == 0x28) {
        /* free-running slot counter, bits 13:6 count 0..159 (stock OS waits for a slot) */
        uint64_t t = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 2000;

        v = (uint32_t)(t % 160) << 6;
    }
    if (size < 4) {
        v >>= (off & 3) * 8;
    }
    if (s->log_access) {
        qemu_log_mask(LOG_UNIMP, "pnx-regs[%s]: read  0x%03x -> 0x%x (size %u) pc=%08x\n",
                      s->name, (unsigned)addr, v, size, current_cpu ? ARM_CPU(current_cpu)->env.regs[15] : 0);
    }
    return v;
}

static void spi_update(PnxRegsState *s)
{
    qemu_set_irq(s->irq, !!(s->regs[0x10 / 4] & 0x80));
}

static void spi_tick(void *opaque)
{
    PnxRegsState *s = opaque;

    s->regs[0x10 / 4] |= 0x80;  // bit7: transfer done
    spi_update(s);
}

static void dsp_irq_update(PnxRegsState *port, PnxRegsState *stat)
{
    qemu_set_irq(port->irq, !!(stat->regs[0x18 / 4] & 0xfffe) || !!(stat->regs[0x1c / 4] & 0xffff));
}

static void dsp_done_tick(void *opaque)
{
    PnxRegsState *port = opaque;

    port->dsp_peer->regs[0x18 / 4] |= 2;
    port->dsp_peer->regs[0x1c / 4] |= 1;      // DSP firmware is up: first channel-0 event
    dsp_irq_update(port, port->dsp_peer);
}

static void dsp_ack_tick(void *opaque)
{
    PnxRegsState *s = opaque;        // c3206 block

    /* DSP side: services the wake request, then reports a channel-0 event */
    s->regs[0x00 / 4] &= ~0x400u;
    s->regs[0x1c / 4] |= 1;
    if (s->dsp_peer) {
        dsp_irq_update(s->dsp_peer, s);
    }
}

static void dsp_tick(void *opaque)
{
    PnxRegsState *port = opaque;

    if (port->dsp_peer && port->dsp_peer->dsp_gate && !(port->dsp_peer->dsp_gate->regs[0x20 / 4] & 0x4000)) {
        /* tick clock gated off by the OS before the tick came due: the DSP side stays silent */
        return;
    }
    if (port->dsp_peer) {
        /* DSP tick: sticky until the OS tick hook acks it (w0c); runs only while tick control is on */
        port->dsp_peer->regs[0x18 / 4] |= 0x80;
        dsp_irq_update(port, port->dsp_peer);
    }
    /* one-shot: the OS re-arms the tick by writing reg4 bit0 again */
}

static void regs_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxRegsState *s = opaque;
    uint32_t off = s->mirror ? addr & (s->mirror - 1) : addr;
    uint32_t *r = &s->regs[(off & ~3) / 4];
    uint32_t old = *r;

    if (size == 4) {
        *r = val;
    } else {
        unsigned sh = (off & 3) * 8;
        uint32_t m = ((1u << (size * 8)) - 1) << sh;
        *r = (*r & ~m) | ((val << sh) & m);
    }
    if (s->name && !strcmp(s->name, "sdi") && (off & ~3) == 0x400) {
        s->sdi_busy = true;
    }
    if (s->name && !strncmp(s->name, "blk-c320", 8) && ((off & ~3) == 0x14 || (off & ~3) == 0x18 || (off & ~3) == 0x1c)) {
        *r = (old & *r);   /* DSP port event/status bits clear when written 0 */
        if (s->dsp_peer) {
            dsp_irq_update(s->dsp_peer, s);
        }
    }
    if (s->name && !strncmp(s->name, "blk-c320", 8) && (off & ~3) == 0x04) {
        /* DSP-port tick control: bit0 enables the DSP tick; the read side is DSP-driven busy status (idle = 0) */
        if (s->dsp_peer && s->dsp_peer->dsp_ticker) {
            if ((val & 1) && s->dsp_gate && !(s->dsp_gate->regs[0x20 / 4] & 0x4000)) {
                /* DSP tick clock gated off (c430+0x20 bit14 clear): no tick is generated */
                timer_del(s->dsp_peer->dsp_ticker);
            } else if (val & 1) {
                if (!timer_pending(s->dsp_peer->dsp_ticker) && !(s->regs[0x18 / 4] & 0x80)) {
                    /* the DSP's tick period as seen by the OS */
                    timer_mod(s->dsp_peer->dsp_ticker, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + DSP_TICK_US);
                }
            } else {
                timer_del(s->dsp_peer->dsp_ticker);
            }
        }
        *r = 0;
    }
    if (s->name && !strcmp(s->name, "blk-c3206") && (off & ~3) == 0x00 && (val & 0x10)) {
        /* DSP audio-path request (charge beep transfer): the DSP side reports
         * completion in status bit 4 */
        s->regs[0x14 / 4] |= 0x10;
    }
    if (s->name && !strcmp(s->name, "blk-c3206") && (off & ~3) == 0x00 && (*r & 0x400) && !(old & 0x400) && s->dsp_ack) {
        timer_mod(s->dsp_ack, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 50);
    }
    if (s->name && !strcmp(s->name, "blk-c14") && (off & ~3) == 0x140) {
        /* ChipIdea USBCMD: RST (bit 1) self-clears when the reset completes */
        *r &= ~2u;
    }
    if (s->name && !strcmp(s->name, "blk-c14")) {
        /* ChipIdea device controller: ENDPTSETUPSTAT/ENDPTPRIME/ENDPTFLUSH/
         * ENDPTCOMPLETE bits are cleared by hardware once the request has been
         * handled; with no USB host attached nothing ever stays pending */
        switch (off & ~3) {
        case 0x1ac:
        case 0x1b0:
        case 0x1b4:
        case 0x1bc:
            *r = 0;
            break;
        }
    }
    if (s->name && !strncmp(s->name, "dspport", 7) && (off & ~3) == 8) {
        uint32_t w = val & 0xffff;
        if (s->dsp_st == 0 && w == 0x2001 && s->dsp_timer) {
            timer_mod(s->dsp_timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 300);
        }
        switch (s->dsp_st) {
        case 0: // command
            s->dsp_id = false;
            if (w == 0xb) {
                s->dsp_id = true;
            } else if (w == 1 || w == 2) {
                s->dsp_bank = w - 1;
                s->dsp_st = 1;
            } else if (w == 5 || w == 6) {
                s->dsp_bank = w - 5;
                s->dsp_st = 4;
            }
            break;
        case 1: s->dsp_addr = w; s->dsp_st = 2; break;
        case 2: s->dsp_cnt = w ? w : 1; s->dsp_st = 3; break;
        case 3:
            s->dsp_mem[s->dsp_bank][s->dsp_addr++ & 0xffff] = w;
            if (--s->dsp_cnt == 0) {
                s->dsp_st = 0;
            }
            break;
        case 4: s->dsp_rd = w; s->dsp_st = 5; break;
        case 5: s->dsp_st = 0; break;
        }
        if (s->dsp_st != 3) { /*keep log small during bulk loads */ }
    }
    if (s->spi) {
        if ((off & ~3) == 0x404) {
            s->spi_left = s->regs[0x404 / 4] & 0xffff;
        } else if ((off & ~3) == 0x14) {
            if (s->spi_left && --s->spi_left) {
                goto spi_done;          // counted transfer: wait for the last byte
            }
            timer_mod(s->spi_timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 40);
        } else if ((off & ~3) == 0x10) {
            if (s->regs[0x10 / 4] & 0x100) {   // bit8 acks bit7 and self-clears
                s->regs[0x10 / 4] &= ~0x180u;
            }
            spi_update(s);
        }
    }
spi_done:
    if (s->alias_on && (off & ~3) == s->alias_src) {
        s->regs[s->alias_dst / 4] = *r;
    }
    if (s->log_access) {
        qemu_log_mask(LOG_UNIMP, "pnx-regs[%s]: write 0x%03x <- 0x%x (size %u) pc=%08x\n",
                      s->name, (unsigned)addr, (uint32_t)val, size, current_cpu ? ARM_CPU(current_cpu)->env.regs[15] : 0);
    }
}

static const MemoryRegionOps regs_ops = {
    .read = regs_read,
    .write = regs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void regs_realize(DeviceState *dev, Error **errp)
{
    PnxRegsState *s = PNX_REGS(dev);

    if (!s->size || s->size > PNX_REGS_MAX) {
        s->size = PNX_REGS_MAX;
    }
    memory_region_init_io(&s->iomem, OBJECT(dev), &regs_ops, s,
                          s->name ? s->name : "pnx-regs", s->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    s->spi = s->name && !strcmp(s->name, "jtag-c3003000");
    s->spi_timer = timer_new_us(QEMU_CLOCK_VIRTUAL, spi_tick, s);
    if (s->name && !strcmp(s->name, "blk-c3206")) {
        s->dsp_ack = timer_new_us(QEMU_CLOCK_VIRTUAL, dsp_ack_tick, s);
    }
    if (s->name && !strcmp(s->name, "dspport0")) {
        s->dsp_timer = timer_new_us(QEMU_CLOCK_VIRTUAL, dsp_done_tick, s);
        s->dsp_ticker = timer_new_us(QEMU_CLOCK_VIRTUAL, dsp_tick, s);

    }
}

static const Property regs_props[] = {
    DEFINE_PROP_STRING("name", PnxRegsState, name),
    DEFINE_PROP_UINT32("size", PnxRegsState, size, PNX_REGS_MAX),
    DEFINE_PROP_UINT32("mirror", PnxRegsState, mirror, 0),
    DEFINE_PROP_BOOL("log", PnxRegsState, log_access, true),
    DEFINE_PROP_BOOL("spi", PnxRegsState, spi, false),
};

/* DSP port emulation: only the "dspport0" block has it */
static bool regs_dsp_needed(void *opaque)
{
    return ((PnxRegsState *)opaque)->dsp_timer != NULL;
}

static const VMStateDescription vmstate_regs_dsp = {
    .name = TYPE_PNX_REGS "/dsp",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = regs_dsp_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_2DARRAY(dsp_mem, PnxRegsState, 2, 0x10000),
        VMSTATE_UINT32(dsp_bank, PnxRegsState),
        VMSTATE_UINT32(dsp_st, PnxRegsState),
        VMSTATE_UINT32(dsp_addr, PnxRegsState),
        VMSTATE_UINT32(dsp_cnt, PnxRegsState),
        VMSTATE_UINT32(dsp_rd, PnxRegsState),
        VMSTATE_BOOL(dsp_id, PnxRegsState),
        VMSTATE_TIMER_PTR(dsp_timer, PnxRegsState),
        VMSTATE_TIMER_PTR(dsp_ticker, PnxRegsState),
        VMSTATE_END_OF_LIST()
    }
};

/* DSP mailbox acknowledge timer: only the "blk-c3206" block has it */
static bool regs_ack_needed(void *opaque)
{
    return ((PnxRegsState *)opaque)->dsp_ack != NULL;
}

static const VMStateDescription vmstate_regs_ack = {
    .name = TYPE_PNX_REGS "/ack",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = regs_ack_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(dsp_ack, PnxRegsState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_regs = {
    .name = TYPE_PNX_REGS,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, PnxRegsState, PNX_REGS_MAX / 4),
        VMSTATE_BOOL(sdi_busy, PnxRegsState),
        VMSTATE_UINT32(spi_left, PnxRegsState),
        VMSTATE_TIMER_PTR(spi_timer, PnxRegsState),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_regs_dsp,
        &vmstate_regs_ack,
        NULL
    }
};

static void regs_reset(DeviceState *dev)
{
    PnxRegsState *s = PNX_REGS(dev);

    if (!s->reset_regs) {                       // machine creation: remember the initial values
        s->reset_regs = g_memdup2(s->regs, sizeof(s->regs));
        return;
    }
    memcpy(s->regs, s->reset_regs, sizeof(s->regs));
    s->sdi_busy = false;
    s->spi_left = 0;
    s->dsp_bank = s->dsp_st = s->dsp_addr = s->dsp_cnt = s->dsp_rd = 0;
    s->dsp_id = false;
    if (s->spi_timer) {
        timer_del(s->spi_timer);
    }
    if (s->dsp_timer) {
        timer_del(s->dsp_timer);
    }
    if (s->dsp_ticker) {
        timer_del(s->dsp_ticker);
    }
    if (s->dsp_ack) {
        timer_del(s->dsp_ack);
    }
}

static void regs_set_irq_level(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    bool b;

    if (visit_type_bool(v, name, &b, errp)) {
        qemu_set_irq(PNX_REGS(obj)->irq, b);
    }
}

static void regs_set_poke(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    uint64_t w;
    PnxRegsState *s = PNX_REGS(obj);

    if (visit_type_uint64(v, name, &w, errp) && (w >> 32) < 0x4000) {
        s->regs[((uint32_t)(w >> 32) & ~3u) / 4] = (uint32_t)w;
    }
}

static void regs_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    object_class_property_add(oc, "poke", "uint64", NULL, NULL, regs_set_poke, NULL, NULL);
    object_class_property_add(oc, "irq-level", "bool", NULL, NULL, regs_set_irq_level, NULL, NULL);

    device_class_set_legacy_reset(dc, regs_reset);

    dc->realize = regs_realize;
    dc->vmsd = &vmstate_regs;
    device_class_set_props(dc, regs_props);
}

static const TypeInfo regs_info = {
    .name = TYPE_PNX_REGS,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxRegsState),
    .class_init = regs_class_init,
};

static void pnx_regs_register_types(void)
{
    type_register_static(&regs_info);
}
type_init(pnx_regs_register_types)
