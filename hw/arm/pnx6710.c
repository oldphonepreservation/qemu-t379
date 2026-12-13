/*
 * Samsung SGH-T379 "Gravity TXT" (ST-Ericsson PNX6710 "Swift", ARM926EJ-S)
 *
 * Machine model built from JTAG/UART bring-up measurements of the real phone
 * and from the pnx67xx Linux port.  Two ways to run it:
 *   - Linux: -kernel Image -dtb t379.dtb (loaded like the SD boot stub does:
 *     r0=0, r1=0xffffffff, r2=DTB, kernel at 0x20008000)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/core/split-irq.h"
#include "hw/sd/sd.h"
#include "system/blockdev.h"
#include "qemu/timer.h"
#include "migration/vmstate.h"
#include "hw/dma/pl080.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "hw/core/qdev-properties.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "hw/core/boards.h"
#include "hw/core/sysbus.h"
#include "hw/core/loader.h"
#include "hw/core/irq.h"
#include "hw/char/serial-mm.h"
#include "hw/pnx67xx/pnx67xx.h"
#include "system/address-spaces.h"
#include "system/device_tree.h"
#include "system/reset.h"
#include "system/system.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"

#define T379_SRAM_BASE     0x00000000
#define T379_SRAM_SIZE     (128 * KiB)
#define T379_RAM_BASE      0x20000000
#define T379_KERNEL_ADDR   0x20008000
#define T379_DTB_ADDR      0x23F00000
#define T379_BOOTNAND_PAGES 64
#define T379_PERIPH_BASE   0xC0000000
#define T379_PERIPH_SIZE   0x40000000

/* register values captured from a running phone (JTAG reads) */
static const struct { uint32_t off, val; } t379_c14_init[] = {
        {0x0, 0x43fa05},
        {0x4, 0x15},
        {0x8, 0x10020001},
        {0xc, 0xd},
        {0x10, 0x80070a10},
        {0x14, 0x810},
        {0x20, 0x90284300},
        {0x24, 0x5214},
        {0x100, 0x1000040},
        {0x104, 0x10011},
        {0x108, 0x6},
        {0x120, 0x1},
        {0x124, 0x186},
        {0x134, 0x3000},
        {0x140, 0x80000},
        {0x144, 0x80},
        {0x160, 0x1010},
        {0x180, 0x1},
        {0x184, 0x1c000004},
        {0x1a4, 0x203120},
        {0x1c0, 0x800080},
};
static const struct { uint32_t off, val; } t379_d18_init[] = {
        {0x0, 0xc},
        {0x4, 0xdeaddead},
        {0x8, 0xdeaddead},
        {0xc, 0xdeaddead},
        {0x10, 0xdeaddead},
        {0x14, 0xdeaddead},
        {0x18, 0xdeaddead},
        {0x1c, 0xdeaddead},
        {0x20, 0xdeaddead},
        {0x30, 0x24},
        {0x34, 0x2ff},
        {0x38, 0x40},
        {0x3c, 0x3fff},
        {0x4c, 0x5},
        {0x58, 0x11},
        {0x5c, 0x12},
        {0x68, 0xdeaddead},
        {0x6c, 0xdeaddead},
        {0x70, 0xdeaddead},
        {0x74, 0xdeaddead},
        {0x78, 0xdeaddead},
        {0x7c, 0xdeaddead},
        {0x80, 0xdeaddead},
        {0x84, 0xdeaddead},
        {0x88, 0xdeaddead},
        {0x8c, 0xdeaddead},
        {0x94, 0xdeaddead},
        {0x98, 0xdeaddead},
        {0x9c, 0xdeaddead},
        {0xa0, 0xdeaddead},
        {0xa4, 0xdeaddead},
        {0xa8, 0xdeaddead},
        {0xac, 0xdeaddead},
        {0xb0, 0xdeaddead},
        {0xb4, 0xdeaddead},
        {0xb8, 0xdeaddead},
        {0xbc, 0xdeaddead},
        {0xc0, 0xdeaddead},
        {0xc4, 0xdeaddead},
        {0xc8, 0xdeaddead},
        {0xcc, 0xdeaddead},
        {0xd0, 0xdeaddead},
        {0xd4, 0xdeaddead},
        {0xd8, 0xdeaddead},
        {0xdc, 0xdeaddead},
        {0xe0, 0xdeaddead},
        {0xe4, 0xdeaddead},
        {0xe8, 0xdeaddead},
        {0xec, 0xdeaddead},
        {0xf0, 0xdeaddead},
        {0xf4, 0xdeaddead},
        {0xf8, 0xdeaddead},
};


#define T379_UART1_BASE    0xC310E000
#define T379_INTC_BASE     0xC1100000
#define T379_NFI_BASE      0xC1300000
#define T379_MTU_BASE      0xC3101000
#define T379_SCTU1_BASE    0xC3102000
#define T379_GPIO_BASE     0xC3104000
#define T379_EXTINT_BASE   0xC3105000
#define T379_I2C1_BASE     0xC310C000
#define T379_CGU_BASE      0xC3200000
#define T379_WDRU_BASE     0xC3203000

/* INTC sources */
#define IRQ_EXTINT3  3
#define IRQ_SCTU1    18
#define T379_FRAME_IRQ 48     /* GSM frame interrupt (stock OS only) */
#define T379_SPI_IRQ   25     /* SPI/SD-slot transfer-done */
#define IRQ_UART1    24

/* GPIO pin numbers: bank * 32 + bit */
#define GPIO_A(n)    (n)
#define GPIO_D(n)    (3 * 32 + (n))

#define TYPE_T379_MACHINE MACHINE_TYPE_NAME("t379")
OBJECT_DECLARE_SIMPLE_TYPE(T379MachineState, T379_MACHINE)

struct T379MachineState {
    MachineState parent;
    ARMCPU *cpu;
    MemoryRegion sram;
    MemoryRegion ram2;
    MemoryRegion periph_catchall;
    DeviceState *nfi;
    QEMUTimer *te_timer;        /* LCD tearing-effect input, GPIO B14 */
    qemu_irq te_pin;
    bool te_level;
};

static const VMStateDescription vmstate_t379_board = {
    .name = "t379-board",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(te_level, T379MachineState),
        VMSTATE_TIMER_PTR(te_timer, T379MachineState),
        VMSTATE_END_OF_LIST()
    }
};

/* the stock display code waits for edges on GPIO B14 (frame sync, ~60 Hz) */
static void t379_te_tick(void *opaque)
{
    T379MachineState *s = opaque;

    s->te_level = !s->te_level;
    qemu_set_irq(s->te_pin, s->te_level);
    timer_mod(s->te_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                           NANOSECONDS_PER_SECOND / 120);
}

/* ---- catch-all for every peripheral address nothing else claimed ---- */
static uint64_t catchall_read(void *opaque, hwaddr addr, unsigned size)
{
    ARMCPU *c = current_cpu ? ARM_CPU(current_cpu) : NULL;

    qemu_log_mask(LOG_UNIMP, "t379: unmapped read  0x%08x (size %u) pc=%08x lr=%08x\n",
                  (unsigned)(T379_PERIPH_BASE + addr), size,
                  c ? c->env.regs[15] : 0, c ? c->env.regs[14] : 0);
    return 0;
}

static void catchall_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    ARMCPU *c = current_cpu ? ARM_CPU(current_cpu) : NULL;

    qemu_log_mask(LOG_UNIMP, "t379: unmapped write 0x%08x <- 0x%x (size %u) pc=%08x lr=%08x\n",
                  (unsigned)(T379_PERIPH_BASE + addr), (uint32_t)val, size,
                  c ? c->env.regs[15] : 0, c ? c->env.regs[14] : 0);
}

static const MemoryRegionOps catchall_ops = {
    .read = catchall_read,
    .write = catchall_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* ---- Linux boot: emulate what the monitor's boot stub does ---- */
static void t379_linux_reset(void *opaque)
{
    ARMCPU *cpu = opaque;
    CPUState *cs = CPU(cpu);

    cpu_reset(cs);
    cpu->env.regs[0] = 0;
    cpu->env.regs[1] = 0xffffffff;
    cpu->env.regs[2] = T379_DTB_ADDR;
    cpu_set_pc(cs, T379_KERNEL_ADDR);
}

/* Stock boot: a watchdog or system reset puts the CPU back at the reset vector;
 * the mask ROM then copies the boot NAND block again (rom_reset reloads it) */
static void t379_stock_reset(void *opaque)
{
    T379MachineState *s = opaque;
    MemoryRegion *mrs[] = { &s->sram, &s->ram2, MACHINE(s)->ram };
    int i;

    /* the boot chain expects the state of a cold start: clear all memory */
    for (i = 0; i < ARRAY_SIZE(mrs); i++) {
        memset(memory_region_get_ram_ptr(mrs[i]), 0, memory_region_size(mrs[i]));
    }
    cpu_reset(CPU(s->cpu));
}

static void t379_load_linux(T379MachineState *s)
{
    MachineState *machine = MACHINE(s);
    g_autofree char *kdata = NULL;
    gsize klen;
    void *fdt;
    int fdt_size;

    if (!g_file_get_contents(machine->kernel_filename, &kdata, &klen, NULL)) {
        error_report("t379: cannot read kernel '%s'", machine->kernel_filename);
        exit(1);
    }
    rom_add_blob_fixed_as("t379.kernel", kdata, klen, T379_KERNEL_ADDR,
                          &address_space_memory);

    if (!machine->dtb) {
        error_report("t379: Linux boot needs -dtb");
        exit(1);
    }
    fdt = load_device_tree(machine->dtb, &fdt_size);
    if (!fdt) {
        error_report("t379: cannot load DTB '%s'", machine->dtb);
        exit(1);
    }
    if (machine->kernel_cmdline && *machine->kernel_cmdline) {
        qemu_fdt_setprop_string(fdt, "/chosen", "bootargs",
                                machine->kernel_cmdline);
    }
    rom_add_blob_fixed_as("t379.dtb", fdt, fdt_size, T379_DTB_ADDR,
                          &address_space_memory);
    qemu_register_reset(t379_linux_reset, s->cpu);
}

static DeviceState *t379_dev(MemoryRegion *sysmem, const char *type,
                             hwaddr base)
{
    DeviceState *dev = qdev_new(type);

    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base);
    return dev;
}

static DeviceState *t379_regs(const char *name, hwaddr base, uint32_t size,
                              uint32_t mirror, bool log)
{
    DeviceState *dev = qdev_new(TYPE_PNX_REGS);

    qdev_prop_set_string(dev, "name", name);
    qdev_prop_set_uint32(dev, "size", size);
    qdev_prop_set_uint32(dev, "mirror", mirror);
    qdev_prop_set_bit(dev, "log", log);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base);
    return dev;
}


/* GSM sleep/frame counter block (0xC3202000): +0x10/+0x14 are 16-bit down
 * counters in 1/16-frame units, +0x2c holds the sub-count nibble. */
typedef struct T379GsmTimer2 {
    MemoryRegion mr;
    uint32_t regs[0x400];
    uint64_t origin;
    uint64_t prev;
} T379GsmTimer2;

static uint64_t gsmt2_ticks(void)
{
    /* 16 ticks per GSM frame (4615 us): the frame ISR credits frames*4615 us to the OS clock */
    return (uint64_t)qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) * 16 / 4615;
}

static uint64_t gsmt2_read(void *opaque, hwaddr addr, unsigned size)
{
    T379GsmTimer2 *t = opaque;
    uint32_t c = (uint32_t)(0xfffff - (gsmt2_ticks() - t->prev));

    switch (addr) {
    case 0x10:
    case 0x14:
        return (c >> 4) & 0xffff;
    case 0x2c:
        return c & 0xf;
    default:
        return t->regs[addr / 4];
    }
}

static void gsmt2_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    T379GsmTimer2 *t = opaque;

    t->regs[addr / 4] = val;
    if (addr == 0) {
        t->prev = t->origin;          /* ISR ack reloads the counters; reads */
        t->origin = gsmt2_ticks();    /* see the time since the previous ack */
    }
}

static const MemoryRegionOps gsmt2_ops = {
    .read = gsmt2_read,
    .write = gsmt2_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static const VMStateDescription vmstate_t379_gsmt2 = {
    .name = "t379-gsmtimer2",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, T379GsmTimer2, 0x400),
        VMSTATE_UINT64(origin, T379GsmTimer2),
        VMSTATE_UINT64(prev, T379GsmTimer2),
        VMSTATE_END_OF_LIST()
    }
};

static void t379_gsmtimer2(MemoryRegion *sysmem)
{
    T379GsmTimer2 *t = g_new0(T379GsmTimer2, 1);

    t->regs[0] = 0x7831;
    t->regs[0x18 / 4] = 0x010c0054;
    memory_region_init_io(&t->mr, NULL, &gsmt2_ops, t, "gsmtimer2", 0x1000);
    memory_region_add_subregion(sysmem, 0xC3202000, &t->mr);
    vmstate_register_any(NULL, &vmstate_t379_gsmt2, t);
}

static void t379_create_soc(T379MachineState *s)
{
    MemoryRegion *sysmem = get_system_memory();
    DeviceState *fci_sd = NULL, *intc, *dev, *gpio, *kbs, *slsplit, *vde, *extint, *i2c, *cgu, *sdi, *scon, *dma;
    DeviceState *dsp0_dev = NULL;
    qemu_irq pic[PNX_INTC_NSRC + 1];
    int i, frame_irq;

    intc = qdev_new(TYPE_PNX_INTC);
    /* The stock OS runs off the GSM frame interrupt (INTC source 48, FIQ,
     * edge style) that the modem would normally program; Linux does not use it. */
    frame_irq = MACHINE(s)->kernel_filename ? 0 : T379_FRAME_IRQ;
    if (frame_irq > 0) {
        qdev_prop_set_uint64(intc, "edge-mask", 1ull << (frame_irq - 1));
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(intc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(intc), 0, T379_INTC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(intc), 0,
                       qdev_get_gpio_in(DEVICE(s->cpu), ARM_CPU_IRQ));
    sysbus_connect_irq(SYS_BUS_DEVICE(intc), 1,
                       qdev_get_gpio_in(DEVICE(s->cpu), ARM_CPU_FIQ));
    for (i = 1; i <= PNX_INTC_NSRC; i++) {
        pic[i] = qdev_get_gpio_in(intc, i);
    }

    t379_dev(sysmem, TYPE_PNX_MTU, T379_MTU_BASE);
    dev = t379_dev(sysmem, TYPE_PNX_FREERUN, 0xC3201000);
    if (frame_irq > 0) {
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[frame_irq]);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 1, qdev_get_gpio_in_named(intc, "frame-sync", 0));
    }
    /* 0xC310E400/E800/EC00: per-unit config banks (values from JTAG dumps taken
     * after AST_POWERON); E800 is a single register mirrored over 0x400 */
    dev = t379_regs("cfg-e400", 0xC310E400, 0x400, 0, false);
    pnx_regs_set(dev, 0x0, 0x5);
    pnx_regs_set(dev, 0x4, 0x4000);
    dev = t379_regs("cfg-e800", 0xC310E800, 0x400, 4, false);
    pnx_regs_set(dev, 0x0, 0x1a);
    dev = t379_regs("cfg-ec00", 0xC310EC00, 0x400, 0, false);
    pnx_regs_set(dev, 0x0, 0x82);
    pnx_regs_set(dev, 0x4, 0x5f37);
    pnx_regs_set(dev, 0x8, 0x3600);
    /* 0xC3100000: chip identification (stock OS compares bits 23:8 of +0x6c
     * against 0x6708.. to pick "PNX6710"; value assumed until dumped) */
    dev = t379_regs("chip-c3100", 0xC3100000, 0x400, 0, true);
    pnx_regs_set(dev, 0x6c, 0x00671000);
    /* 0xC3106000: KBS keypad matrix (INTC 16) */
    kbs = t379_dev(sysmem, TYPE_PNX_KBS, 0xC3106000);
    sysbus_connect_irq(SYS_BUS_DEVICE(kbs), 0, pic[16]);
    /* register banks captured by JTAG right after AST_POWERON (plain storage) */
    dev = t379_regs("jtag-c3002000", 0xC3002000, 0x400, 0, false);
    pnx_regs_set(dev, 0x4, 0x2e08);
    pnx_regs_set(dev, 0x10, 0x1);
    dev = t379_regs("jtag-c300b000", 0xC300B000, 0x400, 0, false);
    pnx_regs_set(dev, 0x8, 0x1);
    dev = t379_regs("jtag-c3003000", 0xC3003000, 0x800, 0, true);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[T379_SPI_IRQ]);
    pnx_regs_set(dev, 0x0, 0x1);
    pnx_regs_set(dev, 0x4, 0x80af8f);
    pnx_regs_set(dev, 0x10, 0x1);
    pnx_regs_set(dev, 0x14, 0x2020);
    pnx_regs_set(dev, 0x1c, 0xffff);
    dev = t379_regs("jtag-c3006000", 0xC3006000, 0x400, 0, false);
    pnx_regs_set(dev, 0x0, 0x282);
    pnx_regs_set(dev, 0x4, 0x40);
    {
        /* FCI (0xC3008000, INTC 27): PL180/181-like card interface, data FIFO window at +0x200.
         * Only built when an SD card is given (-drive if=sd); card detect is GPIO A15 (see the
         * gpio "card-present" property set below).  Without a card the stock OS sees the idle
         * register captures instead. */
        DriveInfo *sdinfo = drive_get(IF_SD, 0, 0);

        if (sdinfo) {
            DeviceState *fci = t379_dev(sysmem, "pl181", 0xC3008000);
            DeviceState *card = qdev_new(TYPE_SD_CARD);
            MemoryRegion *fifo = g_new(MemoryRegion, 1);

            memory_region_init_alias(fifo, OBJECT(fci), "fci-fifo",
                                     sysbus_mmio_get_region(SYS_BUS_DEVICE(fci), 0),
                                     0x80, 0x40);
            memory_region_add_subregion_overlap(sysmem, 0xC3008200, fifo, 1);
            sysbus_connect_irq(SYS_BUS_DEVICE(fci), 0, pic[27]);
            fci_sd = fci;
            qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(sdinfo), &error_fatal);
            qdev_realize_and_unref(card, qdev_get_child_bus(fci, "sd-bus"), &error_fatal);
        } else {
            dev = t379_regs("jtag-c3008000", 0xC3008000, 0x400, 0, false);
            pnx_regs_set(dev, 0x34, 0x40000000);
            pnx_regs_set(dev, 0x50, 0x4);
            pnx_regs_set(dev, 0x104, 0x3e);
        }
    }
    /* video renderer / mixer block: the stock ViRen driver reads the module
     * ID at +0xffc and insists on 0x3600 */
    sysbus_connect_irq(SYS_BUS_DEVICE(t379_dev(sysmem, TYPE_PNX_VIREN, 0xC2200000)), 0, pic[36]);
    /* display/video pipeline blocks 0xC2100000-0xC2103fff: INTC line 20 ISR
     * (0x2002b0b0) reads STATUS/ENABLE/CLEAR at +0xfe0/+0xfe4/+0xfe8 of each */
    dev = t379_regs("vid-c2100000", 0xC2100000, 0x4000, 0, true);
    /* 0xC320A000: A/D converter used by the OS "ha2d1" layer (INTC 13) */
    dev = t379_dev(sysmem, TYPE_PNX_ADC, 0xC320A000);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[13]);
    object_property_add_const_link(OBJECT(s), "adc", OBJECT(dev));   /* qom-set /machine/adc vbat N */
    /* audio block: HAU3 power-up polls a ready bit (bit 9) at +0x60 */
    dev = t379_regs("audio-c3209000", 0xC3209000, 0x1000, 0, true);
    pnx_regs_set(dev, 0x60, 0x200);
    dev = t379_regs("jtag-c2400000", 0xC2400000, 0x400, 0, false);
    pnx_regs_set(dev, 0x30, 0x1d110);
    pnx_regs_set(dev, 0x34, 0x11e34);
    pnx_regs_set(dev, 0x6c, 0x38);
    pnx_regs_set(dev, 0xa4, 0x38);
    pnx_regs_set(dev, 0xdc, 0x38);
    pnx_regs_set(dev, 0x114, 0x38);
    pnx_regs_set(dev, 0x14c, 0x38);
    pnx_regs_set(dev, 0x184, 0x38);
    pnx_regs_set(dev, 0x1bc, 0x38);
    pnx_regs_set(dev, 0x1f4, 0x38);
    pnx_regs_set(dev, 0x22c, 0x38);
    pnx_regs_set(dev, 0x264, 0x38);
    pnx_regs_set(dev, 0x29c, 0x38);
    pnx_regs_set(dev, 0x2d4, 0x38);
    pnx_regs_set(dev, 0x30c, 0x38);
    pnx_regs_set(dev, 0x344, 0x38);
    pnx_regs_set(dev, 0x37c, 0x38);
    pnx_regs_set(dev, 0x3b4, 0x38);
    pnx_regs_set(dev, 0x3ec, 0x38);
    dev = t379_regs("jtag-c2800000", 0xC2800000, 0x400, 0, false);
    /* GSM timer block next to the frame timer: plain storage for now */
    if (frame_irq > 0) {
        t379_gsmtimer2(sysmem);
    } else {
        t379_regs("gsmtimer2", 0xC3202000, 0x1000, 0, false);
    }
    dev = t379_regs("timer-c3000000", 0xC3000000, 0x1000, 0, false);
    pnx_regs_set(dev, 0xffc, 0x0011ffff);   /* module ID, rest 0 at idle */
    /* 0xC3205000: 16-bit block the sleep-entry code polls (booted-idle dump) */
    dev = t379_regs("blk-c3205000", 0xC3205000, 0x1000, 0, false);
    pnx_regs_set(dev, 0x00, 1);
    pnx_regs_set(dev, 0x18, 0x1001);
    pnx_regs_set(dev, 0x1c, 2);
    t379_regs("d170", 0xD1700000, 0x1000, 0, false);   /* slot counter at +0x28 */
    /* 0xD1900000: dump read on real HW (idle values) */
    dev = t379_regs("d190", 0xD1900000, 0x1000, 0, false);
    pnx_regs_set(dev, 0x18, 0x03a977f6);
    pnx_regs_set(dev, 0x1c, 0xffff);
    dev = qdev_new(TYPE_PNX_SCTU);
    if (!MACHINE(s)->kernel_filename) {
        /* stock OS: stand in for the modem start-up the stubbed DSP cannot do */
        qdev_prop_set_bit(dev, "boot-shims", true);
        qdev_prop_set_uint32(dev, "frame-irq", T379_FRAME_IRQ);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, T379_SCTU1_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[IRQ_SCTU1]);
    /* second SCTU (stock OS: init right before enabling INTC source 17) */
    dev = t379_dev(sysmem, TYPE_PNX_SCTU, 0xC3103000);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[17]);

    gpio = qdev_new(TYPE_PNX_GPIO);
    qdev_prop_set_bit(gpio, "card-present", drive_get(IF_SD, 0, 0) != NULL);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(gpio), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 0, T379_GPIO_BASE);
    qdev_connect_gpio_out_named(kbs, "card", 0,
                                qdev_get_gpio_in_named(gpio, "card-toggle", 0));
    qdev_connect_gpio_out_named(kbs, "headset", 0,
                                qdev_get_gpio_in_named(gpio, "headset-toggle", 0));
    qdev_connect_gpio_out_named(kbs, "slider", 0,
                                qdev_get_gpio_in_named(gpio, "slider-toggle", 0));
    s->te_pin = qdev_get_gpio_in_named(gpio, "in", 32 + 14);
    s->te_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, t379_te_tick, s);
    vmstate_register_any(NULL, &vmstate_t379_board, s);
    timer_mod(s->te_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                           NANOSECONDS_PER_SECOND / 120);
    extint = qdev_new(TYPE_PNX_EXTINT);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(extint), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(extint), 0, T379_EXTINT_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(extint), 0, pic[IRQ_EXTINT3]);
    sysbus_connect_irq(SYS_BUS_DEVICE(extint), 1, pic[1]);
    sysbus_connect_irq(SYS_BUS_DEVICE(extint), 2, pic[2]);
    /* GPIO pins that feed EXTINT lines: headset A13, slider A14, PMU nIRQ A25, pad D19 */
    qdev_connect_gpio_out_named(gpio, "pin", GPIO_A(13), qdev_get_gpio_in(extint, 7));
    /* the slider sensor feeds EXTINT line 8 and, to turn the picture, the display */
    slsplit = qdev_new(TYPE_SPLIT_IRQ);
    qdev_prop_set_uint16(slsplit, "num-lines", 2);
    qdev_realize_and_unref(slsplit, NULL, &error_fatal);
    qdev_connect_gpio_out(slsplit, 0, qdev_get_gpio_in(extint, 8));
    qdev_connect_gpio_out_named(gpio, "pin", GPIO_A(14), qdev_get_gpio_in(slsplit, 0));
    /* SD card detect (A15, low = card present) -> EXTINT 9 */
    qdev_connect_gpio_out_named(gpio, "pin", GPIO_A(15), qdev_get_gpio_in(extint, 9));
    qdev_connect_gpio_out_named(gpio, "pin", GPIO_A(25), qdev_get_gpio_in(extint, 21));
    qdev_connect_gpio_out_named(gpio, "pin", GPIO_D(19), qdev_get_gpio_in(extint, 12));

    {
        /* I2C2 (0xC310D000, INTC source 8): same controller, no devices known yet;
         * the PMU address answers here too, everything else is NACKed */
        DeviceState *i2c2 = qdev_new(TYPE_PNX_I2CPMU);

        qdev_prop_set_bit(i2c2, "ack-any", true);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(i2c2), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(i2c2), 0, 0xC310D000);

        qdev_connect_gpio_out_named(i2c2, "irq", 0, pic[8]);
    }
    {
        DeviceState *d = qdev_new(TYPE_PNX_I2CPMU);

        qdev_prop_set_bit(d, "usb-switch", true);   /* FSA9480-style micro-USB switch, slave 0x25 */
        sysbus_realize_and_unref(SYS_BUS_DEVICE(d), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(d), 0, T379_I2C1_BASE);
        i2c = d;
    }
    qdev_connect_gpio_out_named(kbs, "charger-main", 0,
                                qdev_get_gpio_in_named(i2c, "charger-main", 0));
    qdev_connect_gpio_out_named(kbs, "charger-usb", 0,
                                qdev_get_gpio_in_named(i2c, "charger-usb", 0));
    /* stable QOM path: qom-get /machine/pmu keypad-light */
    object_property_add_const_link(OBJECT(s), "pmu", OBJECT(i2c));
    /* the stock OS services I2C1 (PMU) from INTC source 28 */
    qdev_connect_gpio_out_named(i2c, "irq", 0,
                                pic[28]);
    qdev_connect_gpio_out_named(i2c, "nirq", 0,
                                qdev_get_gpio_in_named(gpio, "in", GPIO_A(25)));
    /* micro-USB switch INT# -> EXTINT 6 (found by poking each unidentified line) */
    qdev_connect_gpio_out_named(i2c, "fsa-int", 0, qdev_get_gpio_in(extint, 6));

    t379_dev(sysmem, TYPE_PNX_WDRU, T379_WDRU_BASE);
    s->nfi = t379_dev(sysmem, TYPE_PNX_NFI, T379_NFI_BASE);

    cgu = t379_regs("cgu", T379_CGU_BASE, 0x1000, 0x40, true);
    pnx_regs_set(cgu, 0x00, 0x79);
    pnx_regs_set(cgu, 0x04, 0x003C00F8);   /* SCCON: PLL 416 MHz, HCLK 208 */
    pnx_regs_set(cgu, 0x08, 0xDF);
    pnx_regs_set(cgu, 0x10, 0xAA);
    pnx_regs_set(cgu, 0x14, 0xFF);
    pnx_regs_set(cgu, 0x18, 0x59);
    pnx_regs_set(cgu, 0x1c, 0x59);
    pnx_regs_set(cgu, 0x20, 0xFF);
    pnx_regs_set(cgu, 0x24, 0x69);
    pnx_regs_set(cgu, 0x2c, 7);
    pnx_regs_set(cgu, 0x30, 0xA0B380B8);   /* FIXCON */
    pnx_regs_force1(cgu, 0x30, 1u << 16);  /* clock switch done (bootnand polls it) */
    pnx_regs_force1(cgu, 0x04, 1u << 20);  /* PLL settled (bootnand polls it) */
    pnx_regs_force1(cgu, 0x24, 1u << 20);  /* PLL2 settled */
    pnx_regs_force1(cgu, 0x00, 1u << 16);  /* PLL1 settled */
    pnx_regs_force1(cgu, 0x10, 1u << 16);
    pnx_regs_force1(cgu, 0x14, 1u << 16);
    pnx_regs_force1(cgu, 0x18, 1u << 16);
    pnx_regs_force1(cgu, 0x1C, 1u << 16);
    pnx_regs_force1(cgu, 0x20, 1u << 16);

    /* SDRAM interface: +0x14 status echoes the mode written to +0x10 */
    sdi = t379_regs("sdi", 0xC1200000, 0x1000, 0, true);
    pnx_regs_alias(sdi, 0x10, 0x14);
    pnx_regs_force1(sdi, 0x40c, 3);   /* SDRAM init done (bit 0 init, bit 1 training) */
    /* 0xC4200000: unidentified block; stock OS sets bit 3 then polls bit 0 (ready) */
    dev = t379_regs("dspport0", 0xC4200000, 0x1000, 0, true);
    pnx_regs_force1(dev, 0x0, 3);   /* bit0 ready, bit1 done */
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[20]);
    dsp0_dev = dev;
    dev = t379_regs("dspport1", 0xC4000000, 0x1000, 0, true);   /* second port, same protocol */
    pnx_regs_force1(dev, 0x0, 3);
    dev = t379_regs("blk-c410", 0xC4100000, 0x2000, 0, true);
    pnx_regs_set(dev, 0x0, 0x2011b004);  /* port 1 DSP signature */
    /* 0xC4300000: DSP port data window; 0xC3206000: port DMA/status (+0x10 bit0 = transfer done) */
    dev = t379_regs("blk-c430", 0xC4300000, 0x2000, 0, true);
    pnx_regs_set(dev, 0x0, 0x3030c316);  /* DSP signature the stock OS expects */
    DeviceState *c430_dev = dev;
    dev = t379_regs("blk-c3206", 0xC3206000, 0x400, 0, true);
    PNX_REGS(dev)->dsp_gate = PNX_REGS(c430_dev);
    PNX_REGS(dsp0_dev)->dsp_peer = PNX_REGS(dev);
    PNX_REGS(dev)->dsp_peer = PNX_REGS(dsp0_dev);
    pnx_regs_force1(dev, 0x10, 1);
    pnx_regs_force1(dev, 0x0, 1);
    pnx_regs_force1(dev, 0x14, 1);
    pnx_regs_force1(dev, 0x18, 1);
    dev = t379_regs("blk-c3205", 0xC3205000, 0x400, 0, true);   /* port 1 DMA/status */
    pnx_regs_force1(dev, 0x0, 1);
    pnx_regs_force1(dev, 0x10, 1);
    pnx_regs_force1(dev, 0x14, 1);
    pnx_regs_force1(dev, 0x18, 1);
    pnx_regs_force1(dev, 0x1c, 1);
    /* DMA controller (PL080 layout; the stock loader uses it for NAND reads) */
    dma = qdev_new("pl080");
    PL080(dma)->nchannels = 16;
    qdev_prop_set_uint32(dma, "static-req", (1u << 1) | (1u << 6));   /* UART1 TX, 0xC3003014 sink: always ready */   /* the stock loader uses channel 11 */
    object_property_set_link(OBJECT(dma), "downstream",
                             OBJECT(get_system_memory()), &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dma), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dma), 0, 0xC1000000);
    sysbus_connect_irq(SYS_BUS_DEVICE(dma), 0, pic[29]);
    /* NAND controller DMA requests: peripheral 12 = main data, 13 = spare */
    if (fci_sd) {
        /* FCI is DMA peripheral 0 on the PL080 */
        qdev_connect_gpio_out_named(fci_sd, "dma-req", 0,
                                    qdev_get_gpio_in_named(dma, "req", 0));
    }
    qdev_connect_gpio_out_named(s->nfi, "dma-req", 0,
                                qdev_get_gpio_in_named(dma, "req", 12));
    qdev_connect_gpio_out_named(s->nfi, "dma-req", 1,
                                qdev_get_gpio_in_named(dma, "req", 13));
    qdev_connect_gpio_out_named(s->nfi, "irq", 0, pic[35]);
    /* UART1 DMA: the stock OS sends its console text through DMA channel 8
     * (memory -> peripheral 1); the 16550 is always ready, so keep the TX
     * request asserted */
    /* mask-ROM library HLE: ROM stubs at 0xFFFFF000 call the device */
    {
        DeviceState *hle = qdev_new(TYPE_PNX_ROMHLE);
        MemoryRegion *rom = g_new(MemoryRegion, 1);
        uint32_t stub[16 * 64];
        unsigned k;

        sysbus_realize_and_unref(SYS_BUS_DEVICE(hle), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(hle), 0, 0xC0F00000);

        memset(stub, 0, sizeof(stub));
        for (k = 0; k < 16; k++) {
            uint32_t *p = &stub[k * 64];

            p[0] = cpu_to_le32(0xe59fc020);          /* ldr ip, [pc, #0x20] */
            p[1] = cpu_to_le32(0xe58c0000);          /* str r0, [ip]        */
            p[2] = cpu_to_le32(0xe58c1004);          /* str r1, [ip, #4]    */
            p[3] = cpu_to_le32(0xe58c2008);          /* str r2, [ip, #8]    */
            p[4] = cpu_to_le32(0xe58c300c);          /* str r3, [ip, #0xc]  */
            p[5] = cpu_to_le32(0xe3a01000 | k);      /* mov r1, #k          */
            p[6] = cpu_to_le32(0xe58c1010);          /* str r1, [ip, #0x10] */
            p[7] = cpu_to_le32(0xe59c0014);          /* ldr r0, [ip, #0x14] */
            p[8] = cpu_to_le32(0xe12fff1e);          /* bx lr               */
            p[10] = cpu_to_le32(0xC0F00000);         /* literal             */
        }
        memory_region_init_rom(rom, NULL, "pnx-rom-hle", 0x1000, &error_fatal);
        memory_region_add_subregion(get_system_memory(), 0xFFFFF000, rom);
        address_space_write_rom(&address_space_memory, 0xFFFFF000,
                                MEMTXATTRS_UNSPECIFIED, stub, sizeof(stub));
    }
    /* 0xC3009000: AES engine, unique-key loader and RNG */
    t379_dev(sysmem, TYPE_PNX_AES, 0xC3009000);
    sysbus_connect_irq(SYS_BUS_DEVICE(t379_dev(sysmem, TYPE_PNX_SIM, 0xC310B000)), 0, pic[30]);
    /* system control block */
    scon = t379_regs("scon", 0xC3204000, 0x1000, 0, true);
    vde = t379_dev(sysmem, TYPE_PNX_VDE, 0xC1500000);
    sysbus_connect_irq(SYS_BUS_DEVICE(vde), 0, pic[39]);
    qdev_connect_gpio_out(slsplit, 1, qdev_get_gpio_in_named(vde, "slider", 0));
    qdev_connect_gpio_out_named(i2c, "vibrator", 0, qdev_get_gpio_in_named(vde, "vibrator", 0));
    {
        DeviceState *emc = t379_regs("emc1", 0xD1000000, 0x1000, 0, true);
        DeviceState *emc2 = t379_regs("emc2", 0xD1800000, 0x1000, 0, true);
        DeviceState *c14 = t379_regs("blk-c14", 0xC1400000, 0x200, 0, true);
        int k;

        DeviceState *cam = qdev_new("pnx67xx-cam");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(cam), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(cam), 0, 0xC2800000);   /* camera / JPEG engine (stock camera app) */

        sysbus_connect_irq(SYS_BUS_DEVICE(cam), 0, pic[40]);
        object_property_add_const_link(OBJECT(s), "cam", OBJECT(cam));
        (void)emc;
        for (k = 0; k < ARRAY_SIZE(t379_c14_init); k++) {
            pnx_regs_set(c14, t379_c14_init[k].off, t379_c14_init[k].val);
        }
        for (k = 0; k < ARRAY_SIZE(t379_d18_init); k++) {
            pnx_regs_set(emc2, t379_d18_init[k].off, t379_d18_init[k].val);
        }
        pnx_regs_force1(emc2, 0x48, 1);
        pnx_regs_force1(emc, 0x24, 2);   /* SDRAM init status polled by OS (0xe8dc) */
    }
    pnx_regs_set(scon, 0x0, 0x3622);  /* hardware ID/variant nibbles read by the stock OS (JTAG dump) */
    (void)scon;

    serial_mm_init(sysmem, T379_UART1_BASE, 2, pic[IRQ_UART1], 3250000,
                   serial_hd(0), DEVICE_LITTLE_ENDIAN);
    /* UART2 (0xC310F000): the stock OS initialises it as a 16550; modem link */
    serial_mm_init(sysmem, 0xC310F000, 2, NULL, 3250000,
                   serial_hd(1), DEVICE_LITTLE_ENDIAN);
}

/*
 * Stock boot: the silicon mask ROM (not dumped) copies the first NAND block
 * ("bootnand") to address 0 and runs it.  Do the same, high-level.
 */
#ifdef _WIN32
#include <io.h>
#define t379_seek(fd, off) _lseeki64(fd, off, SEEK_SET)
#else
#define t379_seek(fd, off) lseek(fd, off, SEEK_SET)
#endif

static void t379_load_stock(T379MachineState *s)
{
    g_autofree char *path = object_property_get_str(OBJECT(s->nfi), "file", NULL);
    g_autofree uint8_t *boot = g_malloc(T379_BOOTNAND_PAGES * 2048);
    int fd, i;

    if (!path || (fd = qemu_open_old(path, O_RDONLY | O_BINARY)) < 0) {
        error_report("t379: stock boot needs -global pnx67xx-nfi.file=<NAND image>");
        exit(1);
    }
    for (i = 0; i < T379_BOOTNAND_PAGES; i++) {
        if (t379_seek(fd, (int64_t)i * 2112) < 0 ||
            read(fd, boot + i * 2048, 2048) != 2048) {
            error_report("t379: cannot read NAND page %d", i);
            exit(1);
        }
    }
    close(fd);
    qemu_register_reset(t379_stock_reset, s);   /* before the ROM loader's reset */
    rom_add_blob_fixed_as("t379.bootnand", boot, T379_BOOTNAND_PAGES * 2048,
                          T379_SRAM_BASE, &address_space_memory);
}


static void t379_init(MachineState *machine)
{
    T379MachineState *s = T379_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    Object *cpuobj;

    cpuobj = object_new(machine->cpu_type);
    qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);
    s->cpu = ARM_CPU(cpuobj);

    memory_region_add_subregion(sysmem, T379_RAM_BASE, machine->ram);
    memory_region_init_ram(&s->sram, NULL, "t379.sram", T379_SRAM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, T379_SRAM_BASE, &s->sram);
    /* external memory window the stock OS copies its vectors/code into */
    memory_region_init_ram(&s->ram2, NULL, "t379.ram2", 16 * MiB,
                           &error_fatal);
    memory_region_add_subregion(sysmem, 0xD0000000, &s->ram2);

    /* anything not modelled below logs and reads as zero */
    memory_region_init_io(&s->periph_catchall, NULL, &catchall_ops, s,
                          "t379.periph-catchall", T379_PERIPH_SIZE);
    memory_region_add_subregion_overlap(sysmem, T379_PERIPH_BASE,
                                        &s->periph_catchall, -1000);

    t379_create_soc(s);

    if (machine->kernel_filename) {
        t379_load_linux(s);
    } else {
        t379_load_stock(s);
    }
}

static void t379_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Samsung SGH-T379 Gravity TXT (PNX6710, ARM926EJ-S)";
    mc->init = t379_init;
    mc->ignore_memory_transaction_failures = true;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("arm926");
    mc->default_ram_size = 128 * MiB;
    mc->default_ram_id = "t379.ram";
    mc->max_cpus = 1;
}

static const TypeInfo t379_machine_info = {
    .name = TYPE_T379_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(T379MachineState),
    .class_init = t379_machine_class_init,
};

static void t379_machine_register(void)
{
    type_register_static(&t379_machine_info);
}
type_init(t379_machine_register)
