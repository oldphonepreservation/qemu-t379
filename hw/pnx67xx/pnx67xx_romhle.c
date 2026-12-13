/*
 * PNX67xx mask-ROM HLE.
 *
 * The stock bootnand calls helper routines that live in the on-chip mask ROM
 * at 0xFFFFF000 + 0x100 * n.  In order to not require a chipset ROM dump, each entry point is
 * a tiny ARM stub (placed in a ROM region by the machine) that stores r0-r3
 * into this device and triggers an operation, then returns the result in r0.
 *
 * Identified from bootnand call sites:
 *   slot 0 (0xFFFFF000)  init(ctx)               SHA-1 init
 *   slot 1 (0xFFFFF100)  update(ctx, data, nwords)  SHA-1 update (word count)
 *   slot 2 (0xFFFFF200)  final(ctx)              digest is left at ctx + 8
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "system/address-spaces.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "hw/pnx67xx/pnx67xx.h"

#define PNX_ROMHLE_BASE 0xC0F00000

struct PnxRomHleState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t arg[4];
    uint32_t result;
    /* streaming SHA-1 state (kept as plain fields so it can be migrated) */
    uint32_t sh[5];
    uint64_t sh_len;
    uint8_t sh_blk[64];
};

OBJECT_DECLARE_SIMPLE_TYPE(PnxRomHleState, PNX_ROMHLE)

static uint32_t rol32_(uint32_t v, int n)
{
    return (v << n) | (v >> (32 - n));
}

static void sha1_init(PnxRomHleState *s)
{
    static const uint32_t iv[5] = { 0x67452301, 0xEFCDAB89, 0x98BADCFE,
                                    0x10325476, 0xC3D2E1F0 };

    memcpy(s->sh, iv, sizeof(iv));
    s->sh_len = 0;
    memset(s->sh_blk, 0, sizeof(s->sh_blk));
}

static void sha1_block(PnxRomHleState *s, const uint8_t *p)
{
    uint32_t w[80], a = s->sh[0], b = s->sh[1], c = s->sh[2], d = s->sh[3],
             e = s->sh[4];

    for (int i = 0; i < 16; i++) {
        w[i] = ldl_be_p(p + 4 * i);
    }
    for (int i = 16; i < 80; i++) {
        w[i] = rol32_(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    }
    for (int i = 0; i < 80; i++) {
        uint32_t f, k, t;

        if (i < 20) {
            f = (b & c) | (~b & d); k = 0x5A827999;
        } else if (i < 40) {
            f = b ^ c ^ d; k = 0x6ED9EBA1;
        } else if (i < 60) {
            f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDC;
        } else {
            f = b ^ c ^ d; k = 0xCA62C1D6;
        }
        t = rol32_(a, 5) + f + e + k + w[i];
        e = d; d = c; c = rol32_(b, 30); b = a; a = t;
    }
    s->sh[0] += a; s->sh[1] += b; s->sh[2] += c; s->sh[3] += d; s->sh[4] += e;
}

static void sha1_update(PnxRomHleState *s, const uint8_t *d, size_t n)
{
    while (n--) {
        s->sh_blk[s->sh_len++ & 63] = *d++;
        if ((s->sh_len & 63) == 0) {
            sha1_block(s, s->sh_blk);
        }
    }
}

static void sha1_final(PnxRomHleState *s, uint8_t out[20])
{
    uint64_t bits = s->sh_len * 8;
    uint8_t pad = 0x80, z = 0, lb[8];

    sha1_update(s, &pad, 1);
    while ((s->sh_len & 63) != 56) {
        sha1_update(s, &z, 1);
    }
    stq_be_p(lb, bits);
    sha1_update(s, lb, 8);
    for (int i = 0; i < 5; i++) {
        stl_be_p(out + 4 * i, s->sh[i]);
    }
}

static void romhle_op(PnxRomHleState *s, uint32_t slot)
{
    uint32_t ctx = s->arg[0];

    s->result = 0;
    switch (slot) {
    case 0:                                 // sha1 init
        sha1_init(s);
        break;
    case 1: {                               // sha1 update
        uint32_t len = s->arg[2] * 4;
        g_autofree uint8_t *buf = g_malloc(len ? len : 1);

        address_space_read(&address_space_memory, s->arg[1],
                           MEMTXATTRS_UNSPECIFIED, buf, len);
        sha1_update(s, buf, len);
        break;
    }
    case 2: {                               // sha1 final
        uint8_t dig[20];

        sha1_final(s, dig);
        address_space_write(&address_space_memory, ctx + 8,
                            MEMTXATTRS_UNSPECIFIED, dig, sizeof(dig));
        sha1_init(s);
        break;
    }
    default:
        qemu_log_mask(LOG_UNIMP,
                      "pnx-rom: UNKNOWN ROM function slot %u (0xFFFFF%x00) "
                      "args %08x %08x %08x %08x\n", slot, slot,
                      s->arg[0], s->arg[1], s->arg[2], s->arg[3]);
        break;
    }
}

static uint64_t romhle_read(void *opaque, hwaddr addr, unsigned size)
{
    PnxRomHleState *s = opaque;

    return addr == 0x14 ? s->result : 0;
}

static void romhle_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PnxRomHleState *s = opaque;

    if (addr < 0x10) {
        s->arg[addr / 4] = val;
    } else if (addr == 0x10) {
        romhle_op(s, val);
    }
}

static const MemoryRegionOps romhle_ops = {
    .read = romhle_read,
    .write = romhle_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void romhle_realize(DeviceState *dev, Error **errp)
{
    PnxRomHleState *s = PNX_ROMHLE(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &romhle_ops, s,
                          "pnx-romhle", 0x20);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
}

static const VMStateDescription vmstate_romhle = {
    .name = TYPE_PNX_ROMHLE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(arg, PnxRomHleState, 4),
        VMSTATE_UINT32(result, PnxRomHleState),
        VMSTATE_UINT32_ARRAY(sh, PnxRomHleState, 5),
        VMSTATE_UINT64(sh_len, PnxRomHleState),
        VMSTATE_UINT8_ARRAY(sh_blk, PnxRomHleState, 64),
        VMSTATE_END_OF_LIST()
    }
};

static void romhle_reset(DeviceState *dev)
{
    sha1_init(PNX_ROMHLE(dev));
}

static void romhle_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = romhle_realize;
    device_class_set_legacy_reset(dc, romhle_reset);
    dc->vmsd = &vmstate_romhle;
}

static const TypeInfo romhle_info = {
    .name = TYPE_PNX_ROMHLE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PnxRomHleState),
    .class_init = romhle_class_init,
};

static void romhle_register_types(void)
{
    type_register_static(&romhle_info);
}
type_init(romhle_register_types)
