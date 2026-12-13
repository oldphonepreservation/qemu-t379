/*
 * PNX67xx I2C1 master (0xC310C000) with the PCF50623-compatible PMU on
 * slave 0x70.  Register/frame format as used by the T379 Linux port:
 *   +0x00 DATA  write: bits 7:0 byte, bit 8 START, bit 9 STOP; read: RX FIFO
 *   +0x04 STS   bit 0 done, bit 2 NACK, bit 9 RX FIFO empty, bit 10 TX full
 *   +0x08 CTL, +0x0c CLKHI, +0x10 CLKLO, +0x18 HOLD
 * Transfers complete instantly.  The PMU keeps a flat 256-byte register
 * file; INT1..INT4 (0x01..0x04) clear on read, INT1M..INT4M are 0x05..0x08.
 * nIRQ (active low) is exported as gpio-out "nirq" (wired to GPIO A25).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qapi/visitor.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "system/runstate.h"
#include "hw/core/qdev-properties.h"
#include "hw/pnx67xx/pnx67xx.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "system/address-spaces.h"
#include "exec/memattrs.h"

OBJECT_DECLARE_SIMPLE_TYPE(PnxI2cPmuState, PNX_I2CPMU)

#define I2C_STS_BASE   0x6AC0
#define PMU_ADDR       0x70
#define PMU_INT1       0x01
#define PMU_INTM1      0x05
#define PMU_OOCC1      0x14
#define PMU_OOCS       0x17
/*
 * Keypad-light supply: regulator group 0x70..0x72 (V=0x6c, control 0x71).
 * The stock OS writes control 0xE0 to switch it on and 0x00 to switch it off
 * (confirmed against the boot animation: off at ~25 % of the loading bar when
 * rebooted with the lights on, on again at 100 %, off on the idle timeout).
 */
#define PMU_KLED_C     0x71
#define PMU_KLED_ON    0xe0
/*
 * Vibration motor: regulator group 0x67..0x69 (D4REG: V=0x67, control 0x68).
 * Selecting the "Vibration" sound profile in the stock OS buzzes once: control
 * 0xE1 then 0x01 (voltage 0x6c); same on/off convention as the keypad light.
 */
#define PMU_VIB_C      0x68
#define PMU_VIB_ON     0xe0
#define OOCS_ONKEY     0x01

/* PMU register file read over JTAG/loader from the booted stock OS */
static const uint8_t pmu_stock_state[256] = {
    0x55, 0x06, 0x00, 0x00, 0x40, 0x8a, 0xc0, 0x0f, 0xff, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x58, 0x45, 0x08, 0x40, 0xa6, 0x06, 0xec, 0x8e, 0x4d, 0xe2,
    0x00, 0x00, 0x00, 0x00, 0x28, 0x0a, 0x4f, 0x12, 0x0b, 0x00, 0x00, 0x00, 0x51, 0x02, 0x00, 0x02,
    0x00, 0x4d, 0x0d, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x80, 0x00, 0x00, 0x80, 0x00, 0x00, 0x80, 0x00, 0x00, 0x07, 0x00, 0x00, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0xa0,
    0x41, 0x18, 0xc1, 0x40, 0x58, 0x00, 0x00, 0x6c, 0x00, 0x00, 0x58, 0xe0, 0x00, 0x6c, 0xe1, 0x00,
    0x6c, 0xe0, 0x00, 0x00, 0x00, 0x00, 0x58, 0xa1, 0x44, 0x58, 0xa1, 0x44, 0x58, 0xa4, 0x44, 0x58,
    0xa0, 0x42, 0x50, 0xc1, 0x40, 0x6f, 0x00, 0x40, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0xe4,
    0x00, 0x17, 0x00, 0x00, 0x6a, 0x2d, 0x2d, 0x36, 0x3c, 0x33, 0xe1, 0x40, 0x0a, 0x00, 0x00, 0x00,
    0x00, 0x24, 0xa4, 0x40, 0x1a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x04, 0x07, 0x46, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xc9, 0x2b, 0x1e, 0xab, 0x0b, 0x00, 0x00, 0x00, 0x00, 0x60, 0x01, 0x01, 0x00, 0x00,
};

enum { I2C_IDLE, I2C_WR, I2C_RD };

struct PnxI2cPmuState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq nirq;
    qemu_irq irq;
    uint32_t other[0x1000 / 4];
    uint8_t pmu[256];
    uint8_t rx[16];
    int rx_n;
    uint8_t pend[16];           /* bytes clocked in, visible after a status read */
    int pend_n;
    int mode;
    bool have_ptr;
    uint8_t ptr;
    bool nack;
    bool tdi;
    QEMUTimer *tdi_timer;
    QEMUTimer *onkey_timer;     /* releases the power key after onkey-release-ms */
    uint32_t onkey_release_ms;
    bool onkey_held;            /* power key pressed at reset (cold start) */
    bool pmu_valid;             /* PMU registers survive a later (watchdog) reset */
    uint32_t oocs_reset;
    /* RTC: a 32-bit big-endian seconds counter in regs 0x1c..0x1f (seconds since 1900-01-01),
     * alarm in 0x20..0x23; it follows the host clock from the time it was last set */
    int64_t rtc_saved_s;        /* host seconds when the snapshot was taken */
    int64_t rtc_ofs;            /* counter = rtc_ofs + host seconds */
    uint8_t rtc_shadow[3];      /* bytes written to RTC1..RTC3, applied by the RTC4 write */
    uint64_t rtc_start;         /* initial time, Unix seconds; 0 = host time */
    QEMUTimer *rtc_timer;
    uint32_t int1_reset;
    uint8_t charger;            /* 0 none, 1 mains adapter (MCH), 2 USB (UCHG) */
    uint8_t chg_target;         /* requested charger state not applied yet (0xff = none) */
    QEMUTimer *chg_timer;       /* applies chg_target once the OS has consumed the last event */
    /* micro-USB accessory switch (FSA9480-style, slave 0x25) next to the PMU on I2C1 */
    bool has_fsa;
    bool ack_any;               /* I2C2 bring-up: ack and log every address */
    uint8_t slave;              /* 0 = PMU, 1 = FSA of the transfer in progress */
    uint8_t fsa[0x20];
    qemu_irq vibra;             /* motor supply on/off, for a board-level indicator */
    qemu_irq fsa_int;           /* open-drain INT#, low while an unmasked event is pending */
};

static void pmu_update_nirq(PnxI2cPmuState *s)
{
    int i;
    bool pending = false;

    for (i = 0; i < 4; i++) {
        if (s->pmu[PMU_INT1 + i] & ~s->pmu[PMU_INTM1 + i]) {
            pending = true;
        }
    }
    qemu_set_irq(s->nirq, !pending);
}

/* hwirq numbering as in the Linux driver: 8 * (INT reg - 1) + bit */
static void pmu_raise(PnxI2cPmuState *s, int hwirq)
{
    s->pmu[PMU_INT1 + hwirq / 8] |= 1u << (hwirq % 8);
    pmu_update_nirq(s);
}

/* charger insertion / removal: OOCS status bits and the INT3 events */
#define OOCS_MCHGOK    0x10
#define OOCS_UCHGOK    0x20
#define INT3_MCHINS    0x10
#define INT3_MCHRM     0x20
#define INT3_UCHGINS   0x40
#define INT3_UCHGRM    0x80
#define PMU_INT3       0x03

/* ---- micro-USB switch: reg 0x03/0x04 INT1/INT2 (clear on read), 0x05/0x06 masks,
 * 0x0a/0x0b device type 1/2.  The stock OS reads the device type to tell a wall
 * charger (type 1 bit 6) from a USB cable (type 1 bit 2). ---- */
#define FSA_ADDR       0x25
#define FSA_ID         0x01
#define FSA_CTRL       0x02
#define FSA_INT1       0x03
#define FSA_INT2       0x04
#define FSA_MASK1      0x05
#define FSA_MASK2      0x06
#define FSA_ADC        0x07
#define FSA_DEV1       0x0a
#define FSA_DEV2       0x0b
#define FSA_INT1_ATTACH 0x01
#define FSA_INT1_DETACH 0x02

static void fsa_update(PnxI2cPmuState *s)
{
    bool pend = (s->fsa[FSA_INT1] & ~s->fsa[FSA_MASK1]) ||
                (s->fsa[FSA_INT2] & ~s->fsa[FSA_MASK2]);

    qemu_set_irq(s->fsa_int, !pend);
}

static void fsa_reset(PnxI2cPmuState *s)
{
    memset(s->fsa, 0, sizeof(s->fsa));
    s->fsa[FSA_CTRL] = 0x1f;
    s->fsa[FSA_ADC] = 0x1f;
}

static void fsa_set_charger(PnxI2cPmuState *s, uint8_t old, uint8_t mode)
{
    if (!s->has_fsa) {
        return;
    }
    if (old) {
        s->fsa[FSA_DEV1] = s->fsa[FSA_DEV2] = 0;
        s->fsa[FSA_ADC] = 0x1f;
        s->fsa[FSA_INT1] |= FSA_INT1_DETACH;
    }
    if (mode) {
        s->fsa[FSA_DEV1] = mode == 1 ? 0x40 : 0x04;
        s->fsa[FSA_ADC] = mode == 1 ? 0x0c : 0x1d;
        s->fsa[FSA_INT1] |= FSA_INT1_ATTACH;
    }
    fsa_update(s);
}

static uint8_t fsa_read(PnxI2cPmuState *s, uint8_t reg)
{
    uint8_t v = reg < sizeof(s->fsa) ? s->fsa[reg] : 0;

    qemu_log_mask(LOG_UNIMP, "pnx-fsa: read  reg 0x%02x -> 0x%02x\n", reg, v);
    if (reg == FSA_INT1 || reg == FSA_INT2) {
        s->fsa[reg] = 0;
        fsa_update(s);
        if (s->chg_target != 0xff && !s->fsa[FSA_INT1] && !s->fsa[FSA_INT2]) {
            timer_mod(s->chg_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 8000000000LL);
        }
    }
    return v;
}

static void fsa_write(PnxI2cPmuState *s, uint8_t reg, uint8_t val)
{
    qemu_log_mask(LOG_UNIMP, "pnx-fsa: write reg 0x%02x <- 0x%02x\n", reg, val);
    if (reg >= sizeof(s->fsa) || reg == FSA_ID || reg == FSA_INT1 ||
        reg == FSA_INT2 || reg == FSA_DEV1 || reg == FSA_DEV2) {
        return;
    }
    s->fsa[reg] = val;
    if (reg == FSA_MASK1 || reg == FSA_MASK2) {
        fsa_update(s);
    }
}

static void pmu_apply_charger(PnxI2cPmuState *s, uint8_t mode)
{
    uint8_t old = s->charger;

    if (mode > 2 || mode == old) {
        return;
    }
    s->charger = mode;
    fsa_set_charger(s, old, mode);
    s->pmu[PMU_OOCS] &= ~(OOCS_MCHGOK | OOCS_UCHGOK);
    if (mode == 1) {
        s->pmu[PMU_OOCS] |= OOCS_MCHGOK;
    } else if (mode == 2) {
        s->pmu[PMU_OOCS] |= OOCS_UCHGOK;
    }
    s->pmu[PMU_INT3] |= (old == 1 ? INT3_MCHRM : 0) | (old == 2 ? INT3_UCHGRM : 0) |
                        (mode == 1 ? INT3_MCHINS : 0) | (mode == 2 ? INT3_UCHGINS : 0);
    qemu_log_mask(LOG_UNIMP, "pnx-pmu: charger %s\n",
                  mode == 1 ? "mains" : mode == 2 ? "usb" : "none");
    pmu_update_nirq(s);
}

/* A plug/unplug is only presented once the OS has read the previous event from
 * the USB switch; otherwise attach and detach pile up in one INT1 read and the
 * charging code ends up with "Wrong battery is inserted". */
static void pmu_set_charger(PnxI2cPmuState *s, uint8_t mode)
{
    if (mode > 2) {
        return;
    }
    if (s->has_fsa && (s->fsa[FSA_INT1] || s->fsa[FSA_INT2] || timer_pending(s->chg_timer))) {
        s->chg_target = mode;
        return;
    }
    pmu_apply_charger(s, mode);
}

static uint8_t pmu_charger_wanted(PnxI2cPmuState *s)
{
    return s->chg_target != 0xff ? s->chg_target : s->charger;
}

static void pmu_chg_timer(void *opaque)
{
    PnxI2cPmuState *s = opaque;
    uint8_t t = s->chg_target;

    s->chg_target = 0xff;
    if (t != 0xff) {
        pmu_set_charger(s, t);
    }
}

static void pmu_chg_main(void *opaque, int n, int level)
{
    PnxI2cPmuState *s = opaque;

    if (level) {
        pmu_set_charger(s, pmu_charger_wanted(s) == 1 ? 0 : 1);
    }
}

static void pmu_chg_usb(void *opaque, int n, int level)
{
    PnxI2cPmuState *s = opaque;

    if (level) {
        pmu_set_charger(s, pmu_charger_wanted(s) == 2 ? 0 : 2);
    }
}

static void i2c_get_charger(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    static const char *const n[] = { "none", "mains", "usb" };
    const char *str = n[PNX_I2CPMU(obj)->charger];

    visit_type_str(v, name, (char **)&str, errp);
}

static void i2c_set_charger(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    PnxI2cPmuState *s = PNX_I2CPMU(obj);
    char *str;

    if (!visit_type_str(v, name, &str, errp)) {
        return;
    }
    if (!strcmp(str, "none")) {
        pmu_set_charger(s, 0);
    } else if (!strcmp(str, "mains")) {
        pmu_set_charger(s, 1);
    } else if (!strcmp(str, "usb")) {
        pmu_set_charger(s, 2);
    } else {
        error_setg(errp, "charger must be none, mains or usb");
    }
    g_free(str);
}

static void pmu_onkey(void *opaque, int n, int level)
{
    PnxI2cPmuState *s = opaque;

    if (level) {
        s->pmu[PMU_OOCS] |= OOCS_ONKEY;
        pmu_raise(s, 4);        /* ONKEYR */
    } else {
        s->pmu[PMU_OOCS] &= ~OOCS_ONKEY;
        pmu_raise(s, 5);        /* ONKEYF */
    }
}

static void pmu_onkey_release(void *opaque)
{
    pmu_onkey(opaque, 0, 1);
}

#define PMU_RTC1       0x1c
#define PMU_RTC1A      0x20
#define RTC_EPOCH_1900 2208988800ULL

static int64_t rtc_host_s(void)
{
    return qemu_clock_get_ms(QEMU_CLOCK_REALTIME) / 1000;
}

static uint32_t rtc_counter(PnxI2cPmuState *s)
{
    return (uint32_t)(s->rtc_ofs + rtc_host_s());
}

static void rtc_arm(PnxI2cPmuState *s)
{
    int64_t ms = qemu_clock_get_ms(QEMU_CLOCK_REALTIME);

    timer_mod(s->rtc_timer, (ms / 1000 + 1) * 1000);
}

static void rtc_tick(void *opaque)
{
    PnxI2cPmuState *s = opaque;
    uint32_t cnt = rtc_counter(s);
    uint32_t alarm = ldl_be_p(&s->pmu[PMU_RTC1A]);

    /* SECOND / MINUTE are only latched while unmasked; ALARM always */
    if (!(s->pmu[PMU_INTM1] & 0x02)) {
        s->pmu[PMU_INT1] |= 0x02;
    }
    if (cnt % 60 == 0 && !(s->pmu[PMU_INTM1] & 0x04)) {
        s->pmu[PMU_INT1] |= 0x04;
    }
    if (cnt == alarm) {
        s->pmu[PMU_INT1] |= 0x08;
    }
    pmu_update_nirq(s);
    rtc_arm(s);
}

static uint8_t pmu_read(PnxI2cPmuState *s, uint8_t reg)
{
    if (reg >= PMU_RTC1 && reg < PMU_RTC1 + 4) {
        stl_be_p(&s->pmu[PMU_RTC1], rtc_counter(s));
    }
    uint8_t v = s->pmu[reg];

    qemu_log_mask(LOG_UNIMP, "pnx-pmu: read  reg 0x%02x -> 0x%02x\n", reg, v);
    if (reg >= PMU_INT1 && reg < PMU_INT1 + 4) {
        s->pmu[reg] = 0;
        pmu_update_nirq(s);
    }
    return v;
}

static bool pmu_keypad_light(PnxI2cPmuState *s)
{
    return (s->pmu[PMU_KLED_C] & PMU_KLED_ON) == PMU_KLED_ON;
}

static bool pmu_vibrator(PnxI2cPmuState *s)
{
    return (s->pmu[PMU_VIB_C] & PMU_VIB_ON) == PMU_VIB_ON;
}

static void pmu_write(PnxI2cPmuState *s, uint8_t reg, uint8_t val)
{
    qemu_log_mask(LOG_UNIMP, "pnx-pmu: write reg 0x%02x <- 0x%02x\n", reg, val);
    if (current_cpu && reg == PMU_OOCC1) {
        CPUARMState *e = &ARM_CPU(current_cpu)->env;
        qemu_log_mask(LOG_UNIMP, "pnx-pmu: OOCC1 write from pc=%08x lr=%08x\n", e->regs[15], e->regs[14]);
    }
    if (reg >= PMU_INT1 && reg < PMU_INT1 + 4) {
        return;                 /* read-only status */
    }
    if (reg == PMU_KLED_C &&
        pmu_keypad_light(s) != ((val & PMU_KLED_ON) == PMU_KLED_ON)) {
        qemu_log_mask(LOG_UNIMP, "pnx-pmu: keypad light %s\n",
                      (val & PMU_KLED_ON) == PMU_KLED_ON ? "ON" : "OFF");
    }
    if (reg == PMU_VIB_C &&
        pmu_vibrator(s) != ((val & PMU_VIB_ON) == PMU_VIB_ON)) {
        qemu_log_mask(LOG_UNIMP, "pnx-pmu: vibrator %s (supply 0x%02x)\n",
                      (val & PMU_VIB_ON) == PMU_VIB_ON ? "ON" : "OFF",
                      s->pmu[PMU_VIB_C - 1]);
        qemu_set_irq(s->vibra, (val & PMU_VIB_ON) == PMU_VIB_ON);
    }
    if (reg >= PMU_RTC1 && reg < PMU_RTC1 + 4) {
        /* the time is set when the last (lowest) byte is written */
        if (reg < PMU_RTC1 + 3) {
            s->rtc_shadow[reg - PMU_RTC1] = val;
        } else {
            uint32_t c = (s->rtc_shadow[0] << 24) | (s->rtc_shadow[1] << 16) |
                         (s->rtc_shadow[2] << 8) | val;
            s->rtc_ofs = (int64_t)c - rtc_host_s();
        }
        return;
    }
    s->pmu[reg] = val;
    if (reg >= PMU_INTM1 && reg < PMU_INTM1 + 4) {
        pmu_update_nirq(s);
    } else if (reg == PMU_OOCC1 && (val & 3)) {
        qemu_log_mask(LOG_GUEST_ERROR, "pnx-pmu: GO_OFF, shutting down\n");
        qemu_system_shutdown_request(SHUTDOWN_CAUSE_GUEST_SHUTDOWN);
    }
}

static void i2c_irq_update(PnxI2cPmuState *s)
{
    uint32_t sts = (s->tdi ? 1 : 0) | (s->nack ? 4 : 0) |
                   ((s->mode != I2C_IDLE || timer_pending(s->tdi_timer)) ? 8 : 0);

    qemu_set_irq(s->irq, !!(sts & s->other[0x08 / 4] & 0x1f));
}

static void i2c_tdi_cb(void *opaque)
{
    PnxI2cPmuState *s = opaque;
    s->tdi = true;
    qemu_log_mask(LOG_UNIMP, "pnx-i2c1: TDI set t=%ld\n", (long)qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    i2c_irq_update(s);
}

static void i2c_tx(PnxI2cPmuState *s, uint32_t w)
{
    bool start = w & 0x100, stop = w & 0x200;
    uint8_t b = w & 0xff;

    qemu_log_mask(LOG_UNIMP, "pnx-i2c@%x: tx 0x%03x%s%s\n", (unsigned)s->parent_obj.mmio[0].addr, w & 0x3ff,
                  start ? " START" : "", stop ? " STOP" : "");

    if (start) {
        s->nack = false;
        if ((b >> 1) == FSA_ADDR && s->has_fsa) {
            s->slave = 1;
        } else if ((b >> 1) == PMU_ADDR) {
            s->slave = 0;
        } else if (s->ack_any) {
            s->slave = 2;
        } else {
            s->nack = true;
            s->mode = I2C_IDLE;
            return;
        }
        s->mode = (b & 1) ? I2C_RD : I2C_WR;
        s->have_ptr = false;
        return;
    }
    if (s->slave == 2) {
        qemu_log_mask(LOG_UNIMP, "pnx-i2c2: %s byte 0x%02x\n", s->mode == I2C_WR ? "write" : "read", b);
        if (s->mode == I2C_RD && s->pend_n < (int)sizeof(s->pend)) {
            s->pend[s->pend_n++] = 0;
        }
    } else if (s->mode == I2C_WR) {
        if (!s->have_ptr) {
            s->ptr = b;
            s->have_ptr = true;
        } else {
            (s->slave ? fsa_write : pmu_write)(s, s->ptr++, b);
        }
    } else if (s->mode == I2C_RD) {
        if (s->pend_n < (int)sizeof(s->pend)) {
            s->pend[s->pend_n++] = (s->slave ? fsa_read : pmu_read)(s, s->ptr++);
        }
    }
    if (stop) {
        timer_mod(s->tdi_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000);
        s->mode = I2C_IDLE;
    }
}

static uint64_t i2c_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxI2cPmuState *s = opaque;

    qemu_log_mask(LOG_UNIMP, "pnx-i2c@%x: read  0x%02x pc=%08x\n", (unsigned)s->parent_obj.mmio[0].addr, (unsigned)addr, ARM_CPU(first_cpu)->env.regs[15]);
    switch (addr) {
    case 0x00: {
        uint8_t v = 0;

        if (s->rx_n) {
            v = s->rx[0];
            memmove(s->rx, s->rx + 1, --s->rx_n);
        }
        return v;
    }
    case 0x04:
        while (s->pend_n && s->rx_n < (int)sizeof(s->rx)) {
            s->rx[s->rx_n++] = s->pend[0];
            memmove(s->pend, s->pend + 1, --s->pend_n);
        }
        /* NXP-style status: bit0 TDI, bit2 NAI, bit3 DRMI (TX FIFO has room) */
        return (I2C_STS_BASE & ~0x200u) | (s->tdi ? 1 : 0) | ((s->mode != I2C_IDLE || timer_pending(s->tdi_timer)) ? 8 : 0) | (s->nack ? 4 : 0) |
               (s->rx_n ? 0 : 0x200);
    default:
        return s->other[addr / 4];
    }
}

static void i2c_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxI2cPmuState *s = opaque;

    qemu_log_mask(LOG_UNIMP, "pnx-i2c@%x: write 0x%02x <- 0x%x pc=%08x\n", (unsigned)s->parent_obj.mmio[0].addr, (unsigned)addr, (unsigned)val, ARM_CPU(first_cpu)->env.regs[15]);
    switch (addr) {
    case 0x00:
        i2c_tx(s, val);
        i2c_irq_update(s);
        break;
    case 0x04:
        s->nack = false;
        if (val & 1) {
            s->tdi = false;
            qemu_log_mask(LOG_UNIMP, "pnx-i2c1: TDI clr t=%ld\n", (long)qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        }
        i2c_irq_update(s);
        break;
    case 0x08:
        if (val & 0x100) {      /* soft reset */
            s->rx_n = 0;
            s->pend_n = 0;
            s->mode = I2C_IDLE;
            s->nack = false;
        }
        s->other[addr / 4] = val;
        i2c_irq_update(s);
        break;
    default:
        s->other[addr / 4] = val;
        break;
    }
}

static const MemoryRegionOps i2c_ops = {
    .read = i2c_read,
    .write = i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void i2c_reset(DeviceState *dev)
{
    PnxI2cPmuState *s = PNX_I2CPMU(dev);

    memset(s->other, 0, sizeof(s->other));
    s->rx_n = 0;
    s->pend_n = 0;
    s->mode = I2C_IDLE;
    s->nack = false;
    if (s->pmu_valid) {
        /* an SoC restart (watchdog) does not reset the external PMU */
        pmu_update_nirq(s);
        return;
    }
    s->pmu_valid = true;
    fsa_reset(s);
    s->rtc_ofs = (int64_t)(s->rtc_start ? s->rtc_start : (uint64_t)time(NULL)) +
                 (int64_t)RTC_EPOCH_1900 - rtc_host_s();
    rtc_arm(s);
    memset(s->pmu, 0, sizeof(s->pmu));
    memcpy(s->pmu, pmu_stock_state, sizeof(s->pmu));
    memset(&s->pmu[PMU_INTM1], 0xff, 4);
    s->pmu[0x00] = 0x55;
    s->pmu[PMU_OOCS] = 0x05;    /* ONKEY pin high (idle), battery OK */
    if (s->onkey_held) {
        s->pmu[PMU_OOCS] &= ~OOCS_ONKEY;
        if (s->onkey_release_ms && s->onkey_timer) {
            timer_mod(s->onkey_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->onkey_release_ms);
        }
    }
    s->pmu[PMU_INT1] = s->int1_reset;
    if (s->oocs_reset != 0xffff) {
        s->pmu[PMU_OOCS] = s->oocs_reset;
    }
    s->pmu[0x8e] = 0x08;        /* HCREG 3.0 V */
    s->pmu[0x8f] = 0x01;        /* HCREG off at reset */
    pmu_update_nirq(s);
}



static bool i2c_get_vibrator(Object *obj, Error **errp)
{
    return pmu_vibrator(PNX_I2CPMU(obj));
}

static bool i2c_get_keypad_light(Object *obj, Error **errp)
{
    return pmu_keypad_light(PNX_I2CPMU(obj));
}

static void i2c_realize(DeviceState *dev, Error **errp)
{
    PnxI2cPmuState *s = PNX_I2CPMU(dev);

    s->tdi_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2c_tdi_cb, s);
    s->chg_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, pmu_chg_timer, s);
    s->chg_target = 0xff;
    s->onkey_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, pmu_onkey_release, s);
    s->rtc_timer = timer_new_ms(QEMU_CLOCK_REALTIME, rtc_tick, s);

    memory_region_init_io(&s->iomem, OBJECT(dev), &i2c_ops, s, "pnx-i2c1",
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    qdev_init_gpio_out_named(dev, &s->nirq, "nirq", 1);
    qdev_init_gpio_out_named(dev, &s->fsa_int, "fsa-int", 1);
    qdev_init_gpio_out_named(dev, &s->vibra, "vibrator", 1);
    qdev_init_gpio_out_named(dev, &s->irq, "irq", 1);
    qdev_init_gpio_in_named(dev, pmu_onkey, "onkey", 1);
    qdev_init_gpio_in_named(dev, pmu_chg_main, "charger-main", 1);
    qdev_init_gpio_in_named(dev, pmu_chg_usb, "charger-usb", 1);
}

/* the RTC tick runs on the host clock: re-arm it after a snapshot is loaded */
static int pmu_pre_save(void *opaque)
{
    PnxI2cPmuState *s = opaque;

    s->rtc_saved_s = rtc_host_s();
    return 0;
}

static int pmu_post_load(void *opaque, int version_id)
{
    PnxI2cPmuState *s = opaque;

    /* the guest RTC resumes where it stopped, not at the host's present time */
    s->rtc_ofs -= rtc_host_s() - s->rtc_saved_s;
    rtc_arm(s);
    qemu_set_irq(s->vibra, pmu_vibrator(s));
    return 0;
}

static const VMStateDescription vmstate_i2c = {
    .name = TYPE_PNX_I2CPMU,
    .version_id = 5,
    .minimum_version_id = 5,
    .pre_save = pmu_pre_save,
    .post_load = pmu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(pend, PnxI2cPmuState, 16),
        VMSTATE_INT32(pend_n, PnxI2cPmuState),
        VMSTATE_UINT8_ARRAY(rtc_shadow, PnxI2cPmuState, 3),
        VMSTATE_BOOL(pmu_valid, PnxI2cPmuState),
        VMSTATE_UINT32(oocs_reset, PnxI2cPmuState),
        VMSTATE_UINT32(int1_reset, PnxI2cPmuState),
        VMSTATE_TIMER_PTR(tdi_timer, PnxI2cPmuState),
        VMSTATE_TIMER_PTR(onkey_timer, PnxI2cPmuState),
        VMSTATE_UINT32_ARRAY(other, PnxI2cPmuState, 0x1000 / 4),
        VMSTATE_UINT8_ARRAY(pmu, PnxI2cPmuState, 256),
        VMSTATE_UINT8_ARRAY(rx, PnxI2cPmuState, 16),
        VMSTATE_INT32(rx_n, PnxI2cPmuState),
        VMSTATE_INT32(mode, PnxI2cPmuState),
        VMSTATE_BOOL(have_ptr, PnxI2cPmuState),
        VMSTATE_UINT8(ptr, PnxI2cPmuState),
        VMSTATE_BOOL(nack, PnxI2cPmuState),
        VMSTATE_BOOL(tdi, PnxI2cPmuState),
        VMSTATE_INT64(rtc_ofs, PnxI2cPmuState),
        VMSTATE_INT64(rtc_saved_s, PnxI2cPmuState),
        VMSTATE_UINT8(charger, PnxI2cPmuState),
        VMSTATE_UINT8(slave, PnxI2cPmuState),
        VMSTATE_UINT8(chg_target, PnxI2cPmuState),
        VMSTATE_TIMER_PTR(chg_timer, PnxI2cPmuState),
        VMSTATE_UINT8_ARRAY(fsa, PnxI2cPmuState, 0x20),
        VMSTATE_END_OF_LIST()
    }
};

static const Property i2c_props[] = {
    DEFINE_PROP_BOOL("onkey-held", PnxI2cPmuState, onkey_held, false),
    DEFINE_PROP_UINT32("onkey-release-ms", PnxI2cPmuState, onkey_release_ms, 0),
    DEFINE_PROP_UINT32("oocs", PnxI2cPmuState, oocs_reset, 0xffff),
    DEFINE_PROP_UINT32("int1", PnxI2cPmuState, int1_reset, 0),
    DEFINE_PROP_UINT64("rtc-start", PnxI2cPmuState, rtc_start, 0),
    DEFINE_PROP_BOOL("usb-switch", PnxI2cPmuState, has_fsa, false),
    DEFINE_PROP_BOOL("ack-any", PnxI2cPmuState, ack_any, false),
};

static void i2c_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_props(dc, i2c_props);
    object_class_property_add_bool(oc, "keypad-light", i2c_get_keypad_light,
                                   NULL);
    object_class_property_set_description(oc, "keypad-light",
        "Read-only: keypad light supply state (PMU regulator group 0x70)");

    object_class_property_add_bool(oc, "vibrator", i2c_get_vibrator, NULL);
    object_class_property_set_description(oc, "vibrator",
        "Read-only: vibration motor supply state (PMU regulator group 0x67)");

    object_class_property_add(oc, "charger", "str", NULL, i2c_get_charger,
                              i2c_set_charger, NULL, NULL);
    object_class_property_set_description(oc, "charger",
        "Charger connected to the PMU: none, mains or usb (also keys F10 / F8)");

    dc->realize = i2c_realize;
    dc->vmsd = &vmstate_i2c;
    device_class_set_legacy_reset(dc, i2c_reset);
}

static const TypeInfo i2c_info = {
    .name = TYPE_PNX_I2CPMU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxI2cPmuState),
    .class_init = i2c_class_init,
};

/* ------------------------------------------------------------------ WDRU */
OBJECT_DECLARE_SIMPLE_TYPE(PnxWdruState, PNX_WDRU)

struct PnxWdruState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t regs[0x40 / 4];
    QEMUTimer *timer;
};

static void wdru_expire(void *opaque)
{
    qemu_log_mask(LOG_GUEST_ERROR, "pnx-wdru: watchdog restart\n");
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static uint64_t wdru_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxWdruState *s = opaque;

    return s->regs[(addr & 0x3f) / 4];
}

static void wdru_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxWdruState *s = opaque;

    s->regs[(addr & 0x3f) / 4] = val;
    if (addr == 0x04) {
        /* WDRU_TIM: (re)load the watchdog; the stock OS kicks it with 0x3fff
         * and the Linux port restarts with 5.  Count in 1/1024 s units. */
        if (val & 0x8000) {            /* the boot code writes 0x8000: watchdog off */
            timer_del(s->timer);
        } else {
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      (int64_t)(val & 0x3fff) * (NANOSECONDS_PER_SECOND / 1024));
        }
    }
}

static const MemoryRegionOps wdru_ops = {
    .read = wdru_read,
    .write = wdru_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void wdru_reset(DeviceState *dev)
{
    PnxWdruState *s = PNX_WDRU(dev);

    timer_del(s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    /* four identical units, 0x10 apart (booted-idle dump; unit +8 reads 0x3fff while asleep) */
    for (int u = 0; u < 4; u++) {
        s->regs[u * 4 + 0] = 0x3ff;
        s->regs[u * 4 + 1] = 0x3fff;
        s->regs[u * 4 + 2] = 0x3ff3;
    }
}

static void wdru_realize(DeviceState *dev, Error **errp)
{
    PnxWdruState *s = PNX_WDRU(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &wdru_ops, s, "pnx-wdru",
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, wdru_expire, s);
}

static const VMStateDescription vmstate_wdru = {
    .name = TYPE_PNX_WDRU,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, PnxWdruState),
        VMSTATE_UINT32_ARRAY(regs, PnxWdruState, 0x40 / 4),
        VMSTATE_END_OF_LIST()
    }
};

static void wdru_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->vmsd = &vmstate_wdru;
    dc->realize = wdru_realize;
    device_class_set_legacy_reset(dc, wdru_reset);
}

static const TypeInfo wdru_info = {
    .name = TYPE_PNX_WDRU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxWdruState),
    .class_init = wdru_class_init,
};

static void pnx_i2c_register_types(void)
{
    type_register_static(&i2c_info);
    type_register_static(&wdru_info);
}
type_init(pnx_i2c_register_types)
