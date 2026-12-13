/*
 * PNX67xx NAND flash interface (NFI, 0xC1300000) with a built-in model of the
 * phone's Samsung K9-type 2 Gbit x8 large-page NAND (ID EC AA 10 15 44).
 *
 * Registers (E130 driver + page-read sequence verified on the phone):
 *   +0x00 DATA (one byte per 32-bit access), +0x04 ADDR cycle, +0x08 CMD
 *   cycle, +0x10 CTRL, +0x14 CONFIG, +0x18 STAT (bit0 = ready), +0x20 IEN,
 *   +0x2c TAC, +0x44 TAC_READ.
 *
 * The backing file stores each page as 2048 data bytes followed by its 64
 * spare bytes (2112 bytes per page, 131072 pages).  It is mapped copy-on-
 * write unless persist=on, so the original dump is never modified.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bitmap.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "qemu/cutils.h"
#include "hw/core/qdev.h"
#include "qemu/main-loop.h"
#include "hw/core/irq.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "migration/qemu-file-types.h"
#include "qemu/bitmap.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "qemu/cutils.h"
#include "hw/pnx67xx/pnx67xx.h"

#ifdef _WIN32
#include <io.h>
#define nfi_lseek(fd, off, wh) _lseeki64(fd, off, wh)
#else
#define nfi_lseek(fd, off, wh) lseek(fd, off, wh)
#endif

OBJECT_DECLARE_SIMPLE_TYPE(PnxNfiState, PNX_NFI)

#define NAND_PAGE      2048
#define NAND_OOB       64
#define NAND_PAGE_FULL (NAND_PAGE + NAND_OOB)
#define NAND_PAGES     131072
#define NAND_PPB       64          /* pages per 128 KiB block */
#define NAND_IMG_SIZE  ((size_t)NAND_PAGES * NAND_PAGE_FULL)

enum { M_IDLE, M_ID, M_STATUS, M_READ_ADDR, M_DATA_OUT, M_RND_ADDR,
       M_ERASE_ADDR, M_PROG_ADDR, M_RNDIN_ADDR, M_PROG_DATA, M_PARAM };

static const uint8_t nand_id[] = { 0xec, 0xaa, 0x10, 0x15, 0x44 };

struct PnxNfiState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    char *file;
    bool persist;
    bool dfu;
    uint8_t *img;
    int fd;                     /* backing file when persist=on, else -1 */
    unsigned long *fdirty;      /* pages not yet written back to the file */
    QEMUTimer *flush_timer;
    uint32_t regs[0x100 / 4];
    int mode;
    uint8_t addr[5];
    int naddr;
    uint32_t col, row;
    uint8_t page[NAND_PAGE_FULL];
    uint32_t pos;
    uint32_t dpos, spos;        /* DMA FIFO positions: main / spare */
    bool fs_ecc;
    bool prog_pending;
    bool spare_kick;            /* spare DMA started for the page being programmed */
    bool prog_busy;             /* committed, spare DMA still in flight */
    uint32_t prog_row, prog_pos;                /* page carries valid 512-byte Hamming slots */
    uint32_t eccw[8];           /* HW ECC words (4 pairs) for such pages */
    qemu_irq dma_req[2];        /* PL080 peripheral requests: main / spare */
    qemu_irq irq;               /* completion interrupt (INTC 35 in the stock OS) */
    uint32_t istat;
    bool mirror_pending;
    bool erased_seen;
    int64_t mirror_t;
    QEMUTimer *dma_timer;       /* models tR + transfer latency */
    uint8_t status;
    unsigned long *dirty;       /* pages modified since load (saved in snapshots) */
};

static void nfi_irq_update(PnxNfiState *s)
{
    qemu_set_irq(s->irq, !!(s->istat & s->regs[0x20 / 4]));
}

static PnxNfiState *pnx_nfi_inst;

/* Write modified pages back to the image file (portable: no mmap). */
static void nfi_flush(PnxNfiState *s)
{
    uint32_t row;

    if (s->fd < 0 || !s->fdirty) {
        return;
    }
    for (row = find_first_bit(s->fdirty, NAND_PAGES); row < NAND_PAGES;
         row = find_next_bit(s->fdirty, NAND_PAGES, row + 1)) {
        off_t off = (off_t)row * NAND_PAGE_FULL;

        if (nfi_lseek(s->fd, off, SEEK_SET) != off ||
            qemu_write_full(s->fd, s->img + (size_t)row * NAND_PAGE_FULL,
                            NAND_PAGE_FULL) != NAND_PAGE_FULL) {
            error_report("pnx-nfi: write to '%s' failed", s->file);
            break;
        }
    }
    bitmap_zero(s->fdirty, NAND_PAGES);
}

static void nfi_flush_tick(void *opaque)
{
    PnxNfiState *s = opaque;

    nfi_flush(s);
    timer_mod(s->flush_timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 500);
}

static void nfi_exit_flush(void)
{
    /* registered once; flushes the only NFI instance */
    if (pnx_nfi_inst) {
        nfi_flush(pnx_nfi_inst);
    }
}

static void nfi_mark(PnxNfiState *s, uint32_t row, uint32_t n)
{
    if (s->fd >= 0) {
        if (!s->fdirty) {
            s->fdirty = bitmap_new(NAND_PAGES);
        }
        for (uint32_t i = 0; i < n && row + i < NAND_PAGES; i++) {
            set_bit(row + i, s->fdirty);
        }
    }
    if (!s->dirty) {
        s->dirty = bitmap_new(NAND_PAGES);
    }
    for (uint32_t i = 0; i < n && row + i < NAND_PAGES; i++) {
        set_bit(row + i, s->dirty);
    }
}

static uint8_t *nfi_row_ptr(PnxNfiState *s, uint32_t row)
{
    return s->img && row < NAND_PAGES ? s->img + (size_t)row * NAND_PAGE_FULL
                                      : NULL;
}

static void nfi_dma_bh(void *opaque)
{
    PnxNfiState *s = opaque;

    if (s->mode != M_PROG_DATA && !s->prog_pending) {
        qemu_set_irq(s->dma_req[1], 1);
    }   /* programming: the ECC words only exist once the data has gone through */
    qemu_set_irq(s->dma_req[0], 1);
}


/*
 * 512-byte Hamming code as stored by the stock flash filesystem (inverted,
 * bits: cp1,cp0,cp3,cp2,cp5,cp4 then the 18 line parities).  The NFI
 * delivers it as four (a, b) word pairs which the OS folds back into the
 * three spare bytes; we run that fold backwards with a = 0.
 */
static uint32_t nfi_ecc512(const uint8_t *b)
{
    int lp[18] = { 0 };
    uint8_t col = 0;
    int i, k, t[8], cp[6];
    uint32_t v = 0;

    for (i = 0; i < 512; i++) {
        col ^= b[i];
        if (__builtin_parity(b[i])) {
            for (k = 0; k < 9; k++) {
                lp[2 * k + ((i >> k) & 1)] ^= 1;
            }
        }
    }
    for (k = 0; k < 8; k++) {
        t[k] = (col >> k) & 1;
    }
    cp[0] = t[1] ^ t[3] ^ t[5] ^ t[7];
    cp[1] = t[0] ^ t[2] ^ t[4] ^ t[6];
    cp[2] = t[2] ^ t[3] ^ t[6] ^ t[7];
    cp[3] = t[0] ^ t[1] ^ t[4] ^ t[5];
    cp[4] = t[4] ^ t[5] ^ t[6] ^ t[7];
    cp[5] = t[0] ^ t[1] ^ t[2] ^ t[3];
    v = cp[1] | cp[0] << 1 | cp[3] << 2 | cp[2] << 3 | cp[5] << 4 | cp[4] << 5;
    for (k = 0; k < 18; k++) {
        v |= (uint32_t)lp[k] << (6 + k);
    }
    return ~v & 0xffffff;
}

/*
 * Hardware ECC of one 256-byte segment as delivered by the NFI (verified bit-for-bit against the
 * spare words the phone's DFU loader stored): word bits 0..5 = column parity pairs (bit-index bit
 * 0 even/odd, 1, 2), bits 6..21 = line parity pairs (byte-index bit 0 even/odd ... 7).
 */
static uint32_t nfi_ecc256(const uint8_t *d)
{
    uint32_t lp = 0, col = 0, v = 0;
    int i, k, j;

    for (i = 0; i < 256; i++) {
        col ^= d[i];
        if (__builtin_parity(d[i])) {
            for (k = 0; k < 8; k++) {
                lp ^= 1u << (2 * k + ((i >> k) & 1));
            }
        }
    }
    for (j = 0; j < 3; j++) {
        int e = 0, o = 0;

        for (k = 0; k < 8; k++) {
            if ((col >> k) & 1) {
                if ((k >> j) & 1) {
                    o ^= 1;
                } else {
                    e ^= 1;
                }
            }
        }
        v |= (uint32_t)e << (2 * j) | (uint32_t)o << (2 * j + 1);
    }
    return v | lp << 6;
}

static void nfi_prepare_ecc(PnxNfiState *s)
{
    int k;
    bool all_ok = true, blank = true;

    for (k = 0; k < 4; k++) {
        uint32_t e = nfi_ecc512(s->page + 512 * k);
        const uint8_t *sp = s->page + 2048 + 1 + 16 * k;

        if ((sp[0] | sp[1] << 8 | sp[2] << 16) != e) {
            all_ok = false;
        }
        if (sp[0] != 0xff || sp[1] != 0xff || sp[2] != 0xff) {
            blank = false;
        }
    }
    s->fs_ecc = all_ok && !blank;
    if (s->fs_ecc) {
        for (k = 0; k < 4; k++) {
            uint32_t e = nfi_ecc512(s->page + 512 * k);
            uint32_t b = ~e & 0xffffff;

            b = (b & 0x7fffff) | ((((b >> 23) ^ b ^ (b >> 1)) & 1) << 23);
            s->eccw[2 * k] = 0;
            s->eccw[2 * k + 1] = b;
        }
    }
}

static void nfi_cmd(PnxNfiState *s, uint8_t c)
{
    /* a page-program confirm is queued behind the data still in flight in the
     * controller (the OS streams the spare area by DMA right before it), so it
     * must not cancel that DMA */
    if (!((c == 0x10 && s->mode == M_PROG_DATA) ||
          (c == 0x70 && s->prog_pending))) {
        timer_del(s->dma_timer);
        qemu_set_irq(s->dma_req[0], 0);
        qemu_set_irq(s->dma_req[1], 0);
    }
    uint8_t *p;
    uint32_t b;

    switch (c) {
    case 0xff:                  /* reset */
        s->mode = M_IDLE;
        s->status = 0xe0;
        break;
    case 0x90:
        s->mode = M_ID;
        s->pos = 0;
        break;
    case 0x70:
        s->mode = M_STATUS;
        break;
    case 0xec:
        s->mode = M_PARAM;
        break;
    case 0x00:
        s->mode = M_READ_ADDR;
        s->naddr = 0;
        break;
    case 0x30:
        if (s->mode == M_READ_ADDR && s->naddr >= 5) {
            s->col = (s->addr[0] | s->addr[1] << 8) & 0xfff;
            s->row = s->addr[2] | s->addr[3] << 8 | s->addr[4] << 16;
            p = nfi_row_ptr(s, s->row);
            if (p) {
                memcpy(s->page, p, NAND_PAGE_FULL);
            } else {
                memset(s->page, 0xff, NAND_PAGE_FULL);
            }
            nfi_prepare_ecc(s);
            s->pos = s->col;
            s->dpos = 0;
            s->spos = 0;
            s->mode = M_DATA_OUT;
        }
        break;
    case 0x05:
        s->mode = M_RND_ADDR;
        s->naddr = 0;
        break;
    case 0xe0:
        if (s->mode == M_RND_ADDR && s->naddr >= 2) {
            s->pos = (s->addr[0] | s->addr[1] << 8) & 0xfff;
            s->mode = M_DATA_OUT;
        }
        break;
    case 0x60:
        s->mode = M_ERASE_ADDR;
        s->naddr = 0;
        break;
    case 0xd0:
        if (s->mode == M_ERASE_ADDR && s->naddr >= 3) {
            s->row = s->addr[0] | s->addr[1] << 8 | s->addr[2] << 16;
            s->erased_seen = true;
            b = s->row & ~(NAND_PPB - 1);
            p = nfi_row_ptr(s, b);
            if (p && b + NAND_PPB <= NAND_PAGES) {
                nfi_mark(s, b, NAND_PPB);
                memset(p, 0xff, (size_t)NAND_PPB * NAND_PAGE_FULL);
            }
            s->mode = M_STATUS;
            if (s->regs[0x20 / 4] & 1) {
                s->istat |= 1;
                nfi_irq_update(s);
            }
        }
        break;
    case 0x80:
        memset(s->page, 0xff, sizeof(s->page));   /* page register resets to 0xff */
        s->spare_kick = false;
        s->mode = M_PROG_ADDR;
        s->naddr = 0;
        break;
    case 0x85:                  /* random data input: new column, keep buffer */
        s->mode = M_RNDIN_ADDR;
        s->naddr = 0;
        break;
    case 0x10:
        if (s->mode == M_PROG_DATA) {
            p = nfi_row_ptr(s, s->row);
            if (p) {
                int i;

                nfi_mark(s, s->row, 1);
                for (i = 0; i < NAND_PAGE_FULL; i++) {
                    p[i] &= s->page[i];
                }
            }
            s->prog_row = s->row;
            s->prog_pos = 2048;
            s->prog_pending = true;
            s->mode = M_STATUS;
            s->prog_busy = !pnx_dfu_loader && s->spare_kick;
            if (!s->prog_busy) {
                s->istat |= 1;          /* program done / ready */
                nfi_irq_update(s);
            }
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "pnx-nfi: NAND command 0x%02x\n", c);
        break;
    }
}

/* DMA-mode transfer start: the stock OS writes 3/7 (bit2 = extra mode),
 * the DFU loader writes 1; a bare 5 (bit0 + bit2) is not a start. */
#define NFI_DMA_START(v) (((v) & 3) == 3 || ((v) & 5) == 1)

static void nfi_addr(PnxNfiState *s, uint8_t a)
{
    if (s->naddr < (int)sizeof(s->addr)) {
        s->addr[s->naddr++] = a;
    }
    if (s->mode == M_PROG_ADDR && s->naddr == 5) {
        s->col = (s->addr[0] | s->addr[1] << 8) & 0xfff;
        s->row = s->addr[2] | s->addr[3] << 8 | s->addr[4] << 16;
        memset(s->page, 0xff, sizeof(s->page));
        s->pos = s->col;
        s->mode = M_PROG_DATA;
    } else if (s->mode == M_RNDIN_ADDR && s->naddr == 2) {
        /* 0x85 random input after 0x80: two column cycles only */
        s->pos = (s->addr[0] | s->addr[1] << 8) & 0xfff;
        s->mode = M_PROG_DATA;
    }
}

static uint8_t nfi_data_read(PnxNfiState *s)
{
    switch (s->mode) {
    case M_ID:
        return s->pos < sizeof(nand_id) ? nand_id[s->pos++] : 0;
    case M_STATUS:
        return s->prog_busy ? (s->status & ~0x40) : s->status;
    case M_DATA_OUT:
        return s->pos < NAND_PAGE_FULL ? s->page[s->pos++] : 0xff;
    default:
        return 0xff;
    }
}

static uint64_t nfi_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxNfiState *s = opaque;

    switch (addr) {
    case 0x00: {
        uint8_t v = nfi_data_read(s);
        return v; }
    case 0x1c:
        return 1;
    case 0x18:                  /* ready; mirrors the last non-zero +0x2c write */
        if (s->regs[0x2c / 4] && s->mirror_pending) {
            /* serial shift-out of the +0x2c word: visible briefly, then 0 */
            int64_t dt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->mirror_t;
            return dt < 20000 ? s->regs[0x2c / 4] : dt < 40000 ? 0 : 1;
        }
        return 1;
    case 0x24: {
        return s->istat; }
    case 0x30:                  /* error/ECC status: never an error */
        return 0;
    case 0x34:                  /* DMA spare FIFO (word) */
    case 0x38: {                /* DMA main-data FIFO (word) */
        uint32_t *pp = addr == 0x38 ? &s->dpos : &s->spos;
        /* port 0x34 = ECC words; the dump keeps them at spare[0:32] for
         * pages 0-63 and spare[32:64] afterwards */
        uint32_t base = addr == 0x38 ? 0 : 2048 + (s->row < 64 ? 0 : 32);
        uint32_t lim = addr == 0x38 ? NAND_PAGE_FULL : base + 32;
        uint32_t v = 0xffffffff;

        if (addr == 0x34 && s->fs_ecc) {
            if (*pp < 32) {
                v = s->eccw[*pp / 4];
            }
        } else if (base + *pp + 4 <= lim) {
            memcpy(&v, &s->page[base + *pp], 4);
        }
        *pp += 4;
        /*
         * Request line drops once the FIFO has delivered what the loader
         * programs: the data port streams the whole 2112-byte page (two
         * chained descriptors, 512 + 16 words), the second port 8 words.
         */
        if (*pp >= (addr == 0x38 ? (uint32_t)NAND_PAGE_FULL : 32u)) {
            qemu_set_irq(s->dma_req[addr == 0x38 ? 0 : 1], 0);
            if (addr == 0x38) {
                s->istat |= 2;      /* transfer done */
                nfi_irq_update(s);
            }
        }
        return v;
    }
    default:
        return s->regs[(addr & 0xff) / 4];
    }
}

static void nfi_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxNfiState *s = opaque;
    switch (addr) {
    case 0x00:
        if (s->mode == M_PROG_DATA && s->pos < NAND_PAGE_FULL) {
            s->page[s->pos++] = val;
        }
        break;
    case 0x04:
        nfi_addr(s, val);
        break;
    case 0x08:
        nfi_cmd(s, val);
        break;
    default:
        if (addr == 0x38 && s->mode == M_STATUS && s->prog_pending) {
            /* spare area of the page just committed arrives afterwards */
            uint8_t *rp = nfi_row_ptr(s, s->prog_row);

            if (rp && s->prog_pos + 4 <= NAND_PAGE_FULL) {
                uint32_t w = val, old;

                nfi_mark(s, s->prog_row, 1);
                memcpy(&old, rp + s->prog_pos, 4);
                old &= w;
                memcpy(rp + s->prog_pos, &old, 4);
            }
            s->prog_pos += 4;
            if (s->prog_pos >= NAND_PAGE_FULL) {
                s->prog_pending = false;
                if (s->prog_busy) {
                    s->prog_busy = false;
                    s->istat |= 1;
                }
                qemu_set_irq(s->dma_req[0], 0);
                s->istat |= 2;
                nfi_irq_update(s);
            }
            break;
        }
        if (addr == 0x38 && s->mode == M_PROG_DATA) {
            /* page-program data streamed by DMA/CPU through the data port */
            uint32_t w = val, pend = s->pos;

            if (pend + 4 <= NAND_PAGE_FULL) {
                memcpy(&s->page[pend], &w, 4);
            }
            s->pos = pend + 4;
            if (pend + 4 == 2048 || pend + 4 >= NAND_PAGE_FULL) {
                /* transfer done; HW ECC words for the data written so far */
                if (pend + 4 == 2048) {
                    int k;

                    for (k = 0; k < 4; k++) {
                        uint32_t b = nfi_ecc512(s->page + 512 * k);

                        b = ~b & 0xffffff;
                        b = (b & 0x7fffff) |
                            ((((b >> 23) ^ b ^ (b >> 1)) & 1) << 23);
                        s->eccw[2 * k] = 0;
                        s->eccw[2 * k + 1] = b;
                    }
                    if (pnx_dfu_loader) {
                        for (k = 0; k < 8; k++) {
                            s->eccw[k] = nfi_ecc256(s->page + 256 * k);
                        }
                    }
                    s->fs_ecc = true;
                }
                qemu_set_irq(s->dma_req[0], 0);
                if (pend + 4 == 2048) {
                    /* the OS now DMAs the 8 HW-ECC words out of port 0x34 */
                    s->spos = 0;
                    qemu_set_irq(s->dma_req[1], 1);
                }
                s->istat |= 2;
                nfi_irq_update(s);
            }
            break;
        }
        s->regs[(addr & 0xff) / 4] = val;
        if (addr == 0x2c) {
            s->mirror_pending = val != 0;
            s->mirror_t = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        } else if (addr == 0x28 || addr == 0x10 || addr == 0x20) {
            s->mirror_pending = false;
        }
        if (addr == 0x28) {
            s->istat &= ~(uint32_t)val;
        }
        if (addr == 0x10 && NFI_DMA_START(val)) {
            s->istat &= ~2u;
        }
        if (pnx_dfu_loader && addr == 0x10 && (val & 3) == 2) {
            s->regs[0x10 / 4] &= ~2u;   /* FIFO/ECC flush: self-clearing */
        }
        if (addr == 0x20 || addr == 0x28 || addr == 0x10) {
            nfi_irq_update(s);
        }
        if (addr == 0x10 && NFI_DMA_START(val)) {
            /* start of a DMA-mode transfer: the page arrives after a short
             * delay (the loader updates its bookkeeping after the start) */
            if (!pnx_dfu_loader && s->mode == M_PROG_DATA) {
                s->spare_kick = s->pos >= 2048;
                /* the OS confirms the program right after starting the spare
                 * DMA, so the data has to be on its way immediately */
                timer_mod(s->dma_timer,
                          qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000);
            } else {
                timer_mod(s->dma_timer,
                          qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 30 * 1000);
            }
        }
        break;
    }
}

static const MemoryRegionOps nfi_ops = {
    .read = nfi_read,
    .write = nfi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void nfi_reset(DeviceState *dev)
{
    PnxNfiState *s = PNX_NFI(dev);

    if (s->dma_timer) {
        timer_del(s->dma_timer);
    }
    qemu_set_irq(s->dma_req[0], 0);
    qemu_set_irq(s->dma_req[1], 0);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[0x14 / 4] = 0x5a;
    s->mode = M_IDLE;
    s->status = 0xe0;
    s->naddr = 0;
    s->col = s->row = 0;
    s->pos = s->dpos = s->spos = 0;
    s->prog_pending = s->spare_kick = s->prog_busy = false;
    s->mirror_pending = false;
    s->istat = 0;
    qemu_set_irq(s->irq, 0);
}

bool pnx_dfu_loader;

static void nfi_realize(DeviceState *dev, Error **errp)
{
    PnxNfiState *s = PNX_NFI(dev);

    pnx_dfu_loader = s->dfu;

    memory_region_init_io(&s->iomem, OBJECT(dev), &nfi_ops, s, "pnx-nfi",
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    qdev_init_gpio_out_named(dev, s->dma_req, "dma-req", 2);
    qdev_init_gpio_out_named(dev, &s->irq, "irq", 1);
    s->dma_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, nfi_dma_bh, s);

    s->fd = -1;
    if (s->file) {
        int fd = qemu_open_old(s->file,
                               (s->persist ? O_RDWR : O_RDONLY) | O_BINARY);
        off_t len, done = 0;

        if (fd < 0) {
            error_setg_errno(errp, errno, "pnx-nfi: cannot open '%s'", s->file);
            return;
        }
        len = nfi_lseek(fd, 0, SEEK_END);
        if (len != (off_t)NAND_IMG_SIZE) {
            error_setg(errp, "pnx-nfi: '%s' must be %zu bytes (131072 pages of "
                       "2048+64), got %lld", s->file, NAND_IMG_SIZE,
                       (long long)len);
            close(fd);
            return;
        }
        s->img = g_try_malloc(NAND_IMG_SIZE);
        if (!s->img) {
            error_setg(errp, "pnx-nfi: out of memory");
            close(fd);
            return;
        }
        nfi_lseek(fd, 0, SEEK_SET);
        while (done < len) {
            ssize_t r = read(fd, s->img + done, MIN(len - done, 1 << 20));

            if (r <= 0) {
                error_setg(errp, "pnx-nfi: read of '%s' failed", s->file);
                g_free(s->img);
                s->img = NULL;
                close(fd);
                return;
            }
            done += r;
        }
        if (s->persist) {
            s->fd = fd;
            pnx_nfi_inst = s;
            atexit(nfi_exit_flush);
            s->flush_timer = timer_new_ms(QEMU_CLOCK_REALTIME, nfi_flush_tick, s);
            timer_mod(s->flush_timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 500);
        } else {
            close(fd);
        }
    }
}

static const Property nfi_props[] = {
    DEFINE_PROP_STRING("file", PnxNfiState, file),
    DEFINE_PROP_BOOL("persist", PnxNfiState, persist, false),
    DEFINE_PROP_BOOL("dfu", PnxNfiState, dfu, false),
};

/* Pages written since the backing file was mapped travel with the snapshot,
 * so a loaded snapshot sees the same NAND contents it was taken with. */
static int nfi_dirty_get(QEMUFile *f, void *pv, size_t size,
                         const VMStateField *field)
{
    PnxNfiState *s = pv;
    uint32_t n = qemu_get_be32(f);

    while (n--) {
        uint32_t row = qemu_get_be32(f);
        uint8_t *p = nfi_row_ptr(s, row);

        if (!p) {
            return -EINVAL;
        }
        qemu_get_buffer(f, p, NAND_PAGE_FULL);
        nfi_mark(s, row, 1);
    }
    return 0;
}

static int nfi_dirty_put(QEMUFile *f, void *pv, size_t size,
                         const VMStateField *field, JSONWriter *vmdesc)
{
    PnxNfiState *s = pv;
    uint32_t n = s->dirty ? bitmap_count_one(s->dirty, NAND_PAGES) : 0;
    long row;

    qemu_put_be32(f, n);
    for (row = n ? find_first_bit(s->dirty, NAND_PAGES) : NAND_PAGES;
         row < NAND_PAGES; row = find_next_bit(s->dirty, NAND_PAGES, row + 1)) {
        qemu_put_be32(f, row);
        qemu_put_buffer(f, nfi_row_ptr(s, row), NAND_PAGE_FULL);
    }
    return 0;
}

static const VMStateInfo vmstate_nfi_dirty = {
    .name = "pnx-nfi-dirty-pages",
    .get = nfi_dirty_get,
    .put = nfi_dirty_put,
};

static const VMStateDescription vmstate_nfi = {
    .name = TYPE_PNX_NFI,
    .version_id = 3,
    .minimum_version_id = 3,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, PnxNfiState, 0x100 / 4),
        VMSTATE_UINT32(dpos, PnxNfiState),
        VMSTATE_UINT32(spos, PnxNfiState),
        VMSTATE_BOOL(fs_ecc, PnxNfiState),
        VMSTATE_BOOL(mirror_pending, PnxNfiState),
        VMSTATE_BOOL(erased_seen, PnxNfiState),
        VMSTATE_INT64(mirror_t, PnxNfiState),
        VMSTATE_TIMER_PTR(dma_timer, PnxNfiState),
        {
            .name = "dirty", .version_id = 0, .size = 0,
            .info = &vmstate_nfi_dirty, .flags = VMS_SINGLE,
            .offset = 0,
        },
        VMSTATE_UINT32(istat, PnxNfiState),
        VMSTATE_INT32(mode, PnxNfiState),
        VMSTATE_UINT8_ARRAY(addr, PnxNfiState, 5),
        VMSTATE_INT32(naddr, PnxNfiState),
        VMSTATE_UINT32(col, PnxNfiState),
        VMSTATE_UINT32(row, PnxNfiState),
        VMSTATE_UINT8_ARRAY(page, PnxNfiState, NAND_PAGE_FULL),
        VMSTATE_UINT32(pos, PnxNfiState),
        VMSTATE_UINT8(status, PnxNfiState),
        VMSTATE_BOOL(prog_pending, PnxNfiState),
        VMSTATE_BOOL(spare_kick, PnxNfiState),
        VMSTATE_BOOL(prog_busy, PnxNfiState),
        VMSTATE_UINT32(prog_row, PnxNfiState),
        VMSTATE_UINT32(prog_pos, PnxNfiState),
        VMSTATE_UINT32_ARRAY(eccw, PnxNfiState, 8),
        VMSTATE_END_OF_LIST()
    }
};

static void nfi_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = nfi_realize;
    dc->vmsd = &vmstate_nfi;
    device_class_set_props(dc, nfi_props);
    device_class_set_legacy_reset(dc, nfi_reset);
}

static const TypeInfo nfi_info = {
    .name = TYPE_PNX_NFI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxNfiState),
    .class_init = nfi_class_init,
};

static void pnx_nfi_register_types(void)
{
    type_register_static(&nfi_info);
}
type_init(pnx_nfi_register_types)
