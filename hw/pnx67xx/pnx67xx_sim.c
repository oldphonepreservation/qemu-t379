/*
 * PNX67xx SIM card interface (0xC310B000, INTC source 30), "No SIM mode" model
 *
 * The OS's hUSIM layer drives an ISO 7816 UART through a driver whose
 * registers are (16-bit unless noted):
 *   +0x000  cause bits, write 1 to clear (cause bit = status bit + 3)
 *   +0x020  (byte) control: bit 0 receive enable, bit 3 start waiting for
 *           the answer-to-reset
 *   +0x024  (byte) answer-to-reset waiting time; loading it restarts the count
 *   +0x030  (byte) FIFO status, bit 6 = receive FIFO empty; +0x034 receive
 *           data, +0x040 bit 0 pops it
 *   +0xfe0  raw interrupt status, +0xfe4 enable, +0xfe8 clear (W1C),
 *           +0xfec set; the interrupt is status & enable.
 * The other registers (+0x04..+0x34, +0x800..) are plain read-back storage.
 *
 * With no card inserted the card never answers, so once the driver starts
 * waiting for the ATR the waiting time expires and status bit 5 is raised;
 * the driver's ISR reports that to hUSIM as "no ATR".
 *
 * Copyright (c) 2026.  GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "hw/core/qdev-properties.h"
#include "hw/pnx67xx/pnx67xx.h"

#define SIM_CAUSE    0x000
#define SIM_CTRL     0x020
#define SIM_WAIT     0x024
#define SIM_FIFO_ST  0x030
#define SIM_ISTAT    0xfe0
#define SIM_IEN      0xfe4
#define SIM_ICLR     0xfe8
#define SIM_ISET     0xfec

#define FIFO_RX_EMPTY 0x40    // +0x30 bit 6, the drain loop at 0x25be0 waits for it
#define CTRL_RX      0x01
#define CTRL_START   0x08
#define ST_CARD_DET  0x400     // status bit 10: card detected (seen set on a real phone with a card inserted)
#define ST_ATR_WAIT  0x20      // status bit 5: waiting time expired
#define WAIT_UNIT_NS 100000    // per count of +0x024

OBJECT_DECLARE_SIMPLE_TYPE(PnxSimState, PNX_SIM)

struct PnxSimState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    QEMUTimer *det_timer;
    QEMUTimer *rx_timer;
    QEMUTimer *apdu_timer;
    uint8_t txq[300];
    unsigned tx_n;
    uint8_t resp[32];
    unsigned resp_n;
    uint16_t cur;
    const void *cur_f;
    bool atr_done;
    uint8_t rxq[64];
    unsigned rx_n, rx_i;
    uint32_t rx_bit;            // property: status bit raised when a byte arrives (experiment)
    bool card_answers;          // property: card answers the reset with an ATR
    bool det_done;
    bool card_inactive;         // property: an inactive (unusable) card is inserted
    uint8_t mem[0x1000];
};

static uint32_t sim_get16(PnxSimState *s, unsigned off)
{
    return lduw_le_p(s->mem + off);
}

static void sim_put16(PnxSimState *s, unsigned off, uint32_t v)
{
    stw_le_p(s->mem + off, v);
}

static void sim_update(PnxSimState *s)
{
    qemu_set_irq(s->irq, !!(sim_get16(s, SIM_ISTAT) & sim_get16(s, SIM_IEN)));
}

static void sim_raise(PnxSimState *s, unsigned status_bits)
{
    sim_put16(s, SIM_ISTAT, sim_get16(s, SIM_ISTAT) | status_bits);
    sim_put16(s, SIM_CAUSE, sim_get16(s, SIM_CAUSE) | (status_bits << 3));
    sim_update(s);
}

static void sim_atr_timeout(void *opaque)
{
    PnxSimState *s = opaque;

    sim_raise(s, ST_ATR_WAIT);
}

static const uint8_t sim_atr[] = { 0x3b, 0x90, 0x11, 0x00 };

static void sim_rx_tick(void *opaque)
{
    PnxSimState *s = opaque;

    if (s->rx_i < s->rx_n) {
        qemu_log_mask(LOG_UNIMP, "pnx-sim: rx byte 0x%02x available\n", s->rxq[s->rx_i]);
        sim_raise(s, s->rx_bit);
    }
}


/* ---- tiny virtual GSM SIM (GSM 11.11 subset, does not currently get the phone off "No SIM mode") ---- */
typedef struct SimFile {
    uint16_t id;
    uint8_t type;               // 1 MF, 2 DF, 4 EF
    uint8_t structure;          // EF: 0 transparent, 1 linear fixed, 3 cyclic
    uint8_t reclen;
    uint16_t size;
    const uint8_t *data;        // all 0xff
} SimFile;

static const uint8_t f_iccid[]  = { 0x98, 0x10, 0x10, 0x10, 0x32, 0x54, 0x76, 0x98, 0x10, 0xf0 };
static const uint8_t f_imsi[]   = { 0x08, 0x09, 0x10, 0x10, 0x10, 0x32, 0x54, 0x76, 0x98 };
static const uint8_t f_lp[]     = { 0x01, 0xff };
static const uint8_t f_ad[]     = { 0x00, 0x00, 0x00, 0x02 };
static const uint8_t f_loci[]   = { 0xff, 0xff, 0xff, 0xff, 0x00, 0xf1, 0x10, 0xff, 0xfe, 0x01, 0x00 };
static const uint8_t f_sst[]    = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
static const uint8_t f_acc[]    = { 0x00, 0x80 };
static const uint8_t f_phase[]  = { 0x03 };
static const uint8_t f_kc[]     = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x07 };

static const SimFile sim_files[] = {
    { 0x3f00, 1, 0, 0, 0, NULL },
    { 0x7f20, 2, 0, 0, 0, NULL },
    { 0x7f10, 2, 0, 0, 0, NULL },
    { 0x2fe2, 4, 0, 0, sizeof(f_iccid), f_iccid },
    { 0x6f05, 4, 0, 0, sizeof(f_lp), f_lp },
    { 0x6f07, 4, 0, 0, sizeof(f_imsi), f_imsi },
    { 0x6f20, 4, 0, 0, sizeof(f_kc), f_kc },
    { 0x6f30, 4, 0, 0, 24, NULL },
    { 0x6f31, 4, 0, 0, 1, NULL },
    { 0x6f37, 4, 0, 0, 3, NULL },
    { 0x6f38, 4, 0, 0, sizeof(f_sst), f_sst },
    { 0x6f3e, 4, 0, 0, 8, NULL },
    { 0x6f3f, 4, 0, 0, 8, NULL },
    { 0x6f41, 4, 0, 0, 5, NULL },
    { 0x6f45, 4, 0, 0, 16, NULL },
    { 0x6f46, 4, 0, 0, 17, NULL },
    { 0x6f78, 4, 0, 0, sizeof(f_acc), f_acc },
    { 0x6f7b, 4, 0, 0, 12, NULL },
    { 0x6f7e, 4, 0, 0, sizeof(f_loci), f_loci },
    { 0x6fad, 4, 0, 0, sizeof(f_ad), f_ad },
    { 0x6fae, 4, 0, 0, sizeof(f_phase), f_phase },
    { 0x6fb7, 4, 1, 3, 15, NULL },
    { 0x6f3a, 4, 1, 28, 28 * 10, NULL },
    { 0x6f3c, 4, 1, 176, 176 * 10, NULL },
    { 0x6f40, 4, 1, 28, 28, NULL },
    { 0x6fc5, 4, 1, 18, 18, NULL },
};

static const SimFile *sim_find(uint16_t id)
{
    for (int i = 0; i < ARRAY_SIZE(sim_files); i++) {
        if (sim_files[i].id == id) {
            return &sim_files[i];
        }
    }
    return NULL;
}

static unsigned sim_fcp(const SimFile *f, uint8_t *o)
{
    memset(o, 0, 22);
    o[2] = f->size >> 8;
    o[3] = f->size;
    o[4] = f->id >> 8;
    o[5] = f->id;
    o[6] = f->type;
    if (f->type == 4) {
        o[8] = 0x00;            // read / update: always
        o[9] = 0x00;
        o[10] = 0x00;
        o[11] = 0x01;           // not invalidated
        o[12] = f->structure == 1 ? 2 : 2;
        o[13] = f->structure;
        o[14] = f->reclen;
        return 15;
    }
    o[2] = 0x40;                // free memory
    o[12] = 9;
    o[13] = 0x80;               // CHV1 disabled
    o[14] = 2;
    o[15] = 8;
    o[16] = 2;
    o[18] = 0x83;
    o[19] = 0x8a;
    o[20] = 0x83;
    o[21] = 0x8a;
    return 22;
}

static void sim_apdu(PnxSimState *s)
{
    uint8_t cla = s->mem[0x808], ins = s->mem[0x80c], p1 = s->mem[0x810];
    uint8_t p2 = s->mem[0x814], p3 = s->mem[0x818];
    uint8_t out[256];
    unsigned n = 0;
    uint16_t sw = 0x6d00;
    const SimFile *f;

    qemu_log_mask(LOG_UNIMP, "pnx-sim: APDU %02x %02x %02x %02x %02x tx[%u]= %02x %02x %02x %02x\n",
                  cla, ins, p1, p2, p3, s->tx_n, s->txq[0], s->txq[1], s->txq[2], s->txq[3]);
    if (cla != 0xa0) {
        ins = 0;                /* UICC class: not supported, forces GSM fallback */
        sw = 0x6e00;
    }
    switch (ins) {
    case 0xa4:                                  /* SELECT */
        s->cur = s->tx_n >= 2 ? (s->txq[0] << 8 | s->txq[1]) : 0x3f00;
        f = sim_find(s->cur);
        if (f) {
            s->cur_f = f;
            s->resp_n = sim_fcp(f, s->resp);
            sw = 0x9f00 | s->resp_n;
        } else {
            s->cur_f = NULL;
            sw = 0x9404;
        }
        break;
    case 0xc0:                                  // GET RESPONSE
        n = MIN(p3, s->resp_n);
        memcpy(out, s->resp, n);
        sw = 0x9000;
        break;
    case 0xf2:                                  // STATUS
        if (p3) {
            f = sim_find(0x7f20);
            n = MIN((unsigned)p3, sim_fcp(f, out));
        }
        sw = 0x9000;
        break;
    case 0xb0:                                  // READ BINARY
        f = (const SimFile *)s->cur_f;
        if (!f || f->type != 4) {
            sw = 0x9400;
            break;
        }
        n = p3 ? p3 : 256;
        for (unsigned i = 0; i < n; i++) {
            unsigned off = (p1 << 8 | p2) + i;
            out[i] = !f->data ? 0xff : off < f->size ? f->data[off] : 0xff;
        }
        sw = 0x9000;
        break;
    case 0xb2:                                  // READ RECORD
        f = (const SimFile *)s->cur_f;
        if (!f || f->type != 4 || f->structure == 0) {
            sw = 0x9400;
            break;
        }
        n = p3 ? p3 : f->reclen;
        memset(out, 0xff, n);
        sw = 0x9000;
        break;
    case 0xd6: case 0xdc:                       // UPDATE BINARY / RECORD
    case 0x20: case 0x24: case 0x26: case 0x28: // CHV
    case 0x44: case 0x04:
        sw = 0x9000;
        break;
    case 0x88:                                  // RUN GSM ALGORITHM
        sw = 0x9f0c;
        break;
    default:
        break;
    }
    /* response: data bytes then SW1 SW2 in the RX FIFO, counted in +0x81c */
    memcpy(s->rxq, out, n);
    s->rxq[n] = sw >> 8;
    s->rxq[n + 1] = sw;
    s->rx_n = n + 2;
    s->rx_i = 0;
    s->mem[0x81c] = n ? n : p3;   /* real card: P3 bytes of data (or file-ID length) */
    s->mem[0x820] = sw >> 8;
    s->mem[0x824] = sw;
    s->tx_n = 0;
    timer_mod(s->apdu_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 3000000);
}

static void sim_apdu_done(void *opaque)
{
    PnxSimState *s = opaque;

    s->mem[SIM_CTRL] &= ~(CTRL_START | 0x08);
    sim_raise(s, 0x800);
}

static void sim_det_tick(void *opaque)
{
    PnxSimState *s = opaque;

    s->det_done = true;
    sim_raise(s, ST_CARD_DET);
}

static void sim_ctrl_changed(PnxSimState *s, uint8_t old)
{
    uint8_t cur = s->mem[SIM_CTRL];

    if ((cur & CTRL_START) && !(old & CTRL_START)) {
        /* No card: nothing will ever answer, the waiting time just runs out */
        unsigned wait = s->mem[SIM_WAIT] ? s->mem[SIM_WAIT] : 1;

        if (s->card_answers) {
            memcpy(s->rxq, sim_atr, sizeof(sim_atr));
            s->rx_n = sizeof(sim_atr);
            s->rx_i = 0;
            timer_mod(s->rx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 5000000);
            return;
        }

        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  (int64_t)wait * WAIT_UNIT_NS);
    } else if (!(cur & CTRL_START) && (old & CTRL_START)) {
        timer_del(s->timer);
    }
}

static uint64_t sim_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxSimState *s = opaque;
    uint64_t v = 0;

    memcpy(&v, s->mem + addr, size);
    if (s->card_answers && addr == 0x34 && s->rx_i < s->rx_n) {
        v = s->rxq[s->rx_i];
    }
    if (s->card_answers) {
        qemu_log_mask(LOG_UNIMP, "pnx-sim: read 0x%03x\n", (unsigned)addr);
    }
    if (addr <= SIM_FIFO_ST && addr + size > SIM_FIFO_ST) {
        /* no card, so nothing is ever received: the receive FIFO stays empty */
        bool have = s->card_answers && s->rx_i < s->rx_n;

        v &= ~((uint64_t)FIFO_RX_EMPTY << (8 * (SIM_FIFO_ST - addr)));
        v |= (uint64_t)((have ? 0 : FIFO_RX_EMPTY) | (s->card_inactive ? 0x08 : 0)) << (8 * (SIM_FIFO_ST - addr));
    }
    return le64_to_cpu(v);
}

static void sim_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxSimState *s = opaque;
    uint8_t oldctrl = s->mem[SIM_CTRL];

    if (s->card_answers) {
        qemu_log_mask(LOG_UNIMP, "pnx-sim: write 0x%03x <- 0x%x (%u)\n", (unsigned)addr, (unsigned)val, size);
    }
    if (s->card_answers && s->atr_done && addr == 0x34 && s->tx_n < sizeof(s->txq)) {
        s->txq[s->tx_n++] = val;
    }
    if (s->card_answers && s->atr_done && addr == SIM_CTRL && (val & 0xc1) == 0xc1 && !timer_pending(s->apdu_timer)) {
        s->mem[SIM_CTRL] = val;
        sim_apdu(s);
        return;
    }
    if (addr == 0x40 && (val & 1) && s->rx_i < s->rx_n) {      /* pop the received byte */
        s->rx_i++;
        if (s->rx_i >= s->rx_n && !s->atr_done && s->rx_n == sizeof(sim_atr)) {
            s->atr_done = true;
        }
        if (s->rx_i < s->rx_n && !s->atr_done) {
            timer_mod(s->rx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
        }
    }

    if (addr == SIM_CAUSE) {
        sim_put16(s, SIM_CAUSE, sim_get16(s, SIM_CAUSE) & ~val);
        return;
    }
    if (addr == SIM_ISTAT) {
        return;
    }
    if (addr == SIM_ICLR) {
        sim_put16(s, SIM_ISTAT, sim_get16(s, SIM_ISTAT) & ~val);
        sim_update(s);
        return;
    }
    if (addr == SIM_ISET) {
        sim_raise(s, val & 0xffff);
        return;
    }
    val = cpu_to_le64(val);
    memcpy(s->mem + addr, &val, size);
    if (addr <= SIM_CTRL && addr + size > SIM_CTRL) {
        sim_ctrl_changed(s, oldctrl);
    } else if (addr <= SIM_WAIT && addr + size > SIM_WAIT) {
        /* loading the waiting time restarts the count while it is running */
        if (s->mem[SIM_CTRL] & CTRL_START) {
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      (int64_t)(s->mem[SIM_WAIT] ? s->mem[SIM_WAIT] : 1) *
                      WAIT_UNIT_NS);
        }
    } else if (addr == SIM_IEN) {
        if (s->card_inactive && !s->det_done && (val & ST_CARD_DET) &&
            !timer_pending(s->det_timer)) {
            timer_mod(s->det_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 20000000);
        }
        sim_update(s);
    }
}

static const MemoryRegionOps sim_ops = {
    .read = sim_read,
    .write = sim_write,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void sim_reset(DeviceState *dev)
{
    PnxSimState *s = PNX_SIM(dev);

    timer_del(s->timer);
    timer_del(s->det_timer);
    timer_del(s->rx_timer);
    timer_del(s->apdu_timer);
    s->rx_n = s->rx_i = 0;
    s->tx_n = 0;
    s->atr_done = false;
    s->det_done = false;
    memset(s->mem, 0, sizeof(s->mem));
    sim_update(s);
}

static int sim_post_load(void *opaque, int version_id)
{
    PnxSimState *s = opaque;

    if ((s->mem[SIM_CTRL] & CTRL_START) &&
        !(sim_get16(s, SIM_ISTAT) & ST_ATR_WAIT)) {
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  (int64_t)(s->mem[SIM_WAIT] + 1) * WAIT_UNIT_NS);
    }
    sim_update(s);
    return 0;
}

static const Property sim_props[] = {
    DEFINE_PROP_BOOL("card-inactive", PnxSimState, card_inactive, false),
    DEFINE_PROP_BOOL("card-answers", PnxSimState, card_answers, false),
    DEFINE_PROP_UINT32("rx-bit", PnxSimState, rx_bit, 1),
};

static const VMStateDescription vmstate_sim = {
    .name = "pnx67xx-sim",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = sim_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(mem, PnxSimState, 0x1000),
        VMSTATE_END_OF_LIST()
    }
};

static void sim_realize(DeviceState *dev, Error **errp)
{
    PnxSimState *s = PNX_SIM(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &sim_ops, s, "pnx-sim", 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sim_atr_timeout, s);
    s->det_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sim_det_tick, s);
    s->rx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sim_rx_tick, s);
    s->apdu_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sim_apdu_done, s);
}

static void sim_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = sim_realize;
    device_class_set_legacy_reset(dc, sim_reset);
    dc->vmsd = &vmstate_sim;
    device_class_set_props(dc, sim_props);
}

static const TypeInfo sim_info = {
    .name = TYPE_PNX_SIM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxSimState),
    .class_init = sim_class_init,
};

static void sim_register_types(void)
{
    type_register_static(&sim_info);
}

type_init(sim_register_types)
