/*
 * Samsung SGH-T379 shared definitions
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_PNX67XX_H
#define HW_PNX67XX_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

/* ---- generic register file with logging ("regs") ---- */
#define TYPE_PNX_REGS "pnx67xx-regs"
OBJECT_DECLARE_SIMPLE_TYPE(PnxRegsState, PNX_REGS)

#define PNX_REGS_MAX 0x2000

struct PnxRegsState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    char *name;
    uint32_t size;       // region size in bytes
    uint32_t mirror;     // if non-zero, offsets are masked with (mirror - 1)
    uint32_t regs[PNX_REGS_MAX / 4];
    uint32_t force1[PNX_REGS_MAX / 4];   // bits that always read as 1 (status)
    uint32_t *reset_regs;                // register values at the first reset (restored by later ones)
    uint32_t alias_src;  // writes to this offset are copied to alias_dst
    uint32_t alias_dst;
    bool alias_on;
    bool log_access;
    /* 0xC4200000 DSP shared-memory port state (this is where the stock OS loads and verifies the DSP firmware) */
    uint16_t dsp_mem[2][0x10000];
    uint32_t dsp_bank;
    uint32_t dsp_st, dsp_addr, dsp_cnt, dsp_rd;
    bool dsp_id;
    bool sdi_busy;      // SDI command accepted, completion not yet polled
    /* optional SPI-master TX-complete model (0xC3003000) */
    bool spi;
    uint32_t spi_left;      // bytes still expected in a counted (DMA) transfer
    qemu_irq irq;
    QEMUTimer *spi_timer;
    /* DSP mailbox/PMA completion experiment (dspport0 <-> blk-c3206) */
    QEMUTimer *dsp_timer;
    QEMUTimer *dsp_ticker;
    QEMUTimer *dsp_ack;
    PnxRegsState *dsp_peer;
    PnxRegsState *dsp_gate;   // c430 block: +0x20 bit14 = DSP tick clock enable
};


static inline void pnx_regs_set(DeviceState *d, uint32_t off, uint32_t v)
{
    PNX_REGS(d)->regs[off / 4] = v;
}

/* make 'mask' bits of the register at 'off' always read as 1 */
static inline void pnx_regs_force1(DeviceState *d, uint32_t off, uint32_t mask)
{
    PNX_REGS(d)->force1[off / 4] |= mask;
}

/* writes to 'src' are also stored in 'dst' (handshake/status echo) */
static inline void pnx_regs_alias(DeviceState *d, uint32_t src, uint32_t dst)
{
    PnxRegsState *s = PNX_REGS(d);
    s->alias_src = src;
    s->alias_dst = dst;
    s->alias_on = true;
}

#define TYPE_PNX_INTC     "pnx67xx-intc"
#define TYPE_PNX_MTU      "pnx67xx-mtu"
#define TYPE_PNX_SCTU     "pnx67xx-sctu"
#define TYPE_PNX_GPIO     "pnx67xx-gpio"
#define TYPE_PNX_EXTINT   "pnx67xx-extint"
#define TYPE_PNX_I2CPMU   "pnx67xx-i2c-pmu"
#define TYPE_PNX_NFI      "pnx67xx-nfi"
#define TYPE_PNX_WDRU     "pnx67xx-wdru"
#define TYPE_PNX_ROMHLE   "pnx67xx-romhle"
#define TYPE_PNX_VDE      "pnx67xx-vde"
#define TYPE_PNX_VIREN    "pnx67xx-viren"
#define TYPE_PNX_ADC      "pnx67xx-adc"
#define TYPE_PNX_KBS      "pnx67xx-kbs"
#define TYPE_PNX_SIM      "pnx67xx-sim"
#define TYPE_PNX_AES      "pnx67xx-aes"
#define TYPE_PNX_FREERUN  "pnx67xx-freerun"
#define TYPE_PNX_CLKEDGE  "pnx67xx-clkedge"

#define PNX_INTC_NSRC     64
#define PNX_GPIO_PINS     192   /* banks A..F, 32 pins each */

/* set by -global pnx67xx-nfi.dfu=on: the DFU boot-loader needs a few
 * hardware behaviors that the stock OS contradicts */
extern bool pnx_dfu_loader;

#endif
