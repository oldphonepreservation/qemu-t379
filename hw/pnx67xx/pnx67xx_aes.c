/*
 * PNX67xx AES engine + true random number generator (0xC3009000)
 *
 * The stock OS's crypto layer ("hcrypto") programs this block as follows:
 *   +0x410..0x42c  key words (128/192/256 bit, little-endian words)
 *   +0x434         write 1: load the chip-unique key instead (write 0 to end)
 *   +0x438..0x444  chaining value / IV; updated after every block
 *   +0x5c0         config: bit0 decrypt, bits1-2 key size (0/1/2 = 128/192/256),
 *                  bit3 CBC, bit4 CBC-MAC (result left in the IV registers);
 *                  neither bit = ECB (also used by the software CTR mode)
 *   +0x9d0         enable (bit 0), +0xa00 write 1: reset the data FIFOs
 *   +0xa14         busy (never busy: a block completes instantly)
 *   +0xa28         ID/state, reads 2 when the engine is present
 *   +0xc00..0xc0c data port (a 16-byte aperture so that ldm/stm bursts work):
 *                  every word written pushes input, four words make one block;
 *                  every word read pops the result queue
 *   +0x800..0x80c  RNG: +0x80c/+0x800 enable, +0x804 bit0 data ready,
 *                  +0x808 random word
 * Everything else reads back what was written.  The unique key and the RNG
 * seed are properties, since the real values live in silicon.
 *
 * Copyright (c) 2026.  GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "crypto/aes.h"
#include "hw/pnx67xx/pnx67xx.h"

#define R_KEY      0x410
#define R_KEYLOAD  0x434
#define R_IV       0x438
#define R_CFG      0x5c0
#define R_RNG_CTL  0x800
#define R_RNG_ST   0x804
#define R_RNG_DATA 0x808
#define R_RESET    0xa00
#define R_BUSY     0xa14
#define R_ID       0xa28
#define R_DATA     0xc00
#define FIFO_WORDS 64

OBJECT_DECLARE_SIMPLE_TYPE(PnxAesState, PNX_AES)

struct PnxAesState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t reg[0x2000 / 4];
    uint32_t in[4];
    uint32_t nin;
    uint32_t out[FIFO_WORDS];
    uint32_t ohead, ocount;
    uint32_t rng;
    bool hwkey;
    uint64_t unique_key[2];     /* property: chip-unique 128-bit key */
};

static void aes_words_to_bytes(const uint32_t *w, uint8_t *b, int n)
{
    int i;

    for (i = 0; i < n; i++) {
        stl_le_p(b + 4 * i, w[i]);
    }
}

static void aes_block(PnxAesState *s)
{
    uint32_t cfg = s->reg[R_CFG / 4];
    bool dec = cfg & 1, cbc = cfg & 8, mac = cfg & 16;
    int bits = 128 + 64 * ((cfg >> 1) & 3);
    uint8_t key[32] = { 0 }, ivb[16], inb[16], outb[16];
    AES_KEY k;
    int i;

    if (bits > 256) {
        bits = 256;
    }
    if (s->hwkey) {
        stq_le_p(key, s->unique_key[0]);
        stq_le_p(key + 8, s->unique_key[1]);
        bits = 128;
    } else {
        aes_words_to_bytes(&s->reg[R_KEY / 4], key, 8);
    }
    aes_words_to_bytes(&s->reg[R_IV / 4], ivb, 4);
    aes_words_to_bytes(s->in, inb, 4);

    if (dec) {
        AES_set_decrypt_key(key, bits, &k);
    } else {
        AES_set_encrypt_key(key, bits, &k);
    }
    if (mac) {
        for (i = 0; i < 16; i++) {
            inb[i] ^= ivb[i];
        }
        AES_set_encrypt_key(key, bits, &k);
        AES_encrypt(inb, outb, &k);
        for (i = 0; i < 4; i++) {
            s->reg[R_IV / 4 + i] = ldl_le_p(outb + 4 * i);
        }
        return;
    }
    if (dec) {
        AES_decrypt(inb, outb, &k);
        if (cbc) {
            for (i = 0; i < 16; i++) {
                outb[i] ^= ivb[i];
            }
        }
    } else {
        if (cbc) {
            for (i = 0; i < 16; i++) {
                inb[i] ^= ivb[i];
            }
        }
        AES_encrypt(inb, outb, &k);
    }
    if (cbc) {
        /* the chaining value is always the ciphertext block */
        const uint8_t *ct = dec ? (const uint8_t *)NULL : outb;
        uint8_t save[16];

        if (dec) {
            aes_words_to_bytes(s->in, save, 4);
            ct = save;
        }
        for (i = 0; i < 4; i++) {
            s->reg[R_IV / 4 + i] = ldl_le_p(ct + 4 * i);
        }
    }
    for (i = 0; i < 4; i++) {
        uint32_t idx = (s->ohead + s->ocount) % FIFO_WORDS;

        if (s->ocount < FIFO_WORDS) {
            s->out[idx] = ldl_le_p(outb + 4 * i);
            s->ocount++;
        }
    }
}

static uint64_t aes_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxAesState *s = opaque;
    uint32_t v;

    if (addr >= R_DATA && addr < R_DATA + 16) {
        v = 0;
        if (s->ocount) {
            v = s->out[s->ohead];
            s->ohead = (s->ohead + 1) % FIFO_WORDS;
            s->ocount--;
        }
        return v;
    }
    switch (addr & ~3) {
    case R_BUSY:
        v = 0;
        break;
    case R_RNG_ST:
        v = 1;
        break;
    case R_RNG_DATA:
        s->rng ^= s->rng << 13;
        s->rng ^= s->rng >> 17;
        s->rng ^= s->rng << 5;
        v = s->rng;
        break;
    default:
        v = s->reg[(addr & ~3) / 4];
        break;
    }
    return v >> ((addr & 3) * 8);
}

static void aes_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxAesState *s = opaque;

    addr &= ~3;
    if (addr >= R_DATA && addr < R_DATA + 16) {
        s->in[s->nin++] = val;
        if (s->nin == 4) {
            s->nin = 0;
            aes_block(s);
        }
        return;
    }
    switch (addr) {
    case R_KEYLOAD:
        s->hwkey = val & 1;
        break;
    case R_RESET:
        if (val & 1) {
            s->nin = 0;
            s->ohead = s->ocount = 0;
        }
        break;
    default:
        break;
    }
    s->reg[addr / 4] = val;
}

static const MemoryRegionOps aes_ops = {
    .read = aes_read,
    .write = aes_write,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void aes_reset(DeviceState *dev)
{
    PnxAesState *s = PNX_AES(dev);

    memset(s->reg, 0, sizeof(s->reg));
    s->reg[R_ID / 4] = 2;
    s->nin = s->ohead = s->ocount = 0;
    s->hwkey = false;
    s->rng = 0x2545f491;
}

static const VMStateDescription vmstate_aes = {
    .name = "pnx67xx-aes",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(reg, PnxAesState, 0x2000 / 4),
        VMSTATE_UINT32_ARRAY(in, PnxAesState, 4),
        VMSTATE_UINT32(nin, PnxAesState),
        VMSTATE_UINT32_ARRAY(out, PnxAesState, FIFO_WORDS),
        VMSTATE_UINT32(ohead, PnxAesState),
        VMSTATE_UINT32(ocount, PnxAesState),
        VMSTATE_UINT32(rng, PnxAesState),
        VMSTATE_BOOL(hwkey, PnxAesState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property aes_props[] = {
    DEFINE_PROP_UINT64("unique-key-lo", PnxAesState, unique_key[0],
                       0x8a3f12c45be06d97ULL),
    DEFINE_PROP_UINT64("unique-key-hi", PnxAesState, unique_key[1],
                       0x1c77e0b9a4d25f38ULL),
};

static void aes_realize(DeviceState *dev, Error **errp)
{
    PnxAesState *s = PNX_AES(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &aes_ops, s, "pnx-aes", 0x2000);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
}

static void aes_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = aes_realize;
    device_class_set_legacy_reset(dc, aes_reset);
    dc->vmsd = &vmstate_aes;
    device_class_set_props(dc, aes_props);
}

static const TypeInfo aes_info = {
    .name = TYPE_PNX_AES,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxAesState),
    .class_init = aes_class_init,
};

static void aes_register_types(void)
{
    type_register_static(&aes_info);
}

type_init(aes_register_types)
