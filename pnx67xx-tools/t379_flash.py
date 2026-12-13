#!/usr/bin/env python3
"""
t379_flash.py - build a stock SGH-T379 NAND image by running the phone's own flash loader in QEMU.

The stock flasher (DFU loader "DFU_B Jul 09 2008", 72,424 bytes) is loaded into SRAM of the emulated
machine with its boot-source tag set to "UART"; this script then speaks the same command protocol the
Windows flash tool uses over USB, but over the emulated UART, and streams the original firmware files
to it.  The loader erases and programs the emulated NAND itself.

STATUS: complete.  All partitions flash (~20 min); the raw ones (IMAGE, LOWMODE, LCDACT, RBDELTA, RBUA, MAIN,
PAGED, LFS) come out identical to a real phone's dump - page data AND spare/ECC bytes.  The FS images
(app/app2/app3) are already 2112-byte main+spare pages; after `A 1 0xF2` the loader's FTL path wants exactly
one such page per L (its address advances by 2048 per 2112 received) and its receive buffer is moved to DDR
(patched literals at 0x8d8/0x45c0, T379_BUF); every FS page lands verbatim (data+spare) in the partition.
As on the real phone, the flashed phone still has to do its first boot: the stock OS formats the system
volumes, shows "Please wait as the phone will automatically restart after full reset is performed" and then
restarts through the watchdog.  The script runs that first boot too (about a minute; QEMU -no-reboot exits at
the restart) so the image it writes boots straight to the idle screen.  --no-first-boot skips it.
The image holds no data from any real phone.  Env: T379_TRACE=1 (commands), T379_SKIP=a,b (skip
partitions), T379_CHUNK=n (L packet size), T379_DEBUG=1 (monitor on /tmp/t379mon.sock),
T379_QEMU_ARGS="..." (extra QEMU arguments).
"""
import os, socket, struct, subprocess, sys, tempfile, time, zlib

PS, PAGES = 2112, 131072
BAD = (109, 465, 1303, 1444, 1589)          # factory bad blocks of the reference phone
MCFG = bytes.fromhex(
    "4d00000200000002000080000000800000030000000000000804000000000000000100000880000000000002"
    "000000400803002c010100000000084000000014000a0019006400")  # 'M' + device/flash configuration
# (name, file, flash offset, mode)  -- order and modes as the stock flasher
PARTS = [
    ("IMAGE", "T379UV.bmp", 0x20000, 0x12), ("LOWMODE", "lowpowermode.bmp", 0x80000, 0x12),
    ("LCDACT", "T379UV.bootlcdact", 0xE0000, 0x11), ("RBDELTA", "T379UV.delta", 0x4F00000, 0x15),
    ("RBUA", "T379UV.fota", 0x4D00000, 0x13), ("MAIN", "T379UV.cla/ER_FLASH_CB", 0x100000, 0x19),
    ("PAGED", "T379UV.cla/ER_PAGE_FLASH_CB", 0x1500000, 0x19),
    ("LFS", "T379UV_TMOUSA_LFS.rc1", 0x2500000, 0x19),
    ("app", "T379UV_TMOUSA_FS_1.image", 0x5100000, 0xF2), ("app2", "T379UV_TMOUSA_FS_2.image", 0xD280000, 0xF2),
    ("app3", "T379UV_TMOUSA_FS_3.image", 0xE280000, 0xF2),
]
ERASE = [(0x20000, 0x60000), (0x80000, 0x60000), (0xE0000, 0x20000), (0x4F00000, 0x200000), (0x4D00000, 0x200000),
         (0x100000, 0x1400000), (0x1500000, 0x1000000), (0x2500000, 0x2800000), (0x5100000, 0x8180000),
         (0xD280000, 0x1000000), (0xE280000, 0x1300000)]

CHUNK = int(os.environ.get("T379_CHUNK", 16384))

def crc32(b):                               # the loader's CRC: reflected CRC-32, seed 0xFFFFFFFF, no final xor
    return ~zlib.crc32(b) & 0xFFFFFFFF

class Link:
    def __init__(s, path):
        s.s = socket.socket(socket.AF_UNIX)
        for _ in range(100):
            try: s.s.connect(path); break
            except OSError: time.sleep(0.1)
        else: raise SystemExit("cannot connect to the emulated UART")
    def tx(s, b): s.s.sendall(b)
    def rx(s, n, t=600):
        s.s.settimeout(t); out = b""
        while len(out) < n:
            d = s.s.recv(n - len(out))
            if not d: raise SystemExit("emulator closed the link")
            out += d
        return out
    def cmd(s, op, *words, reply=1, t=600):
        if os.environ.get('T379_TRACE'): print('>', op, [hex(w) for w in words], flush=True)
        s.tx(op + b"".join(struct.pack("<I", w) for w in words)); r = s.rx(reply, t)
        return r

def main():
    a = sys.argv[1:]
    if len(a) < 4 or "--loader" not in a: sys.exit(__doc__)
    fw, out = a[0], a[1]; loader = a[a.index("--loader") + 1]
    qemu = a[a.index("--qemu") + 1] if "--qemu" in a else "qemu-system-arm"
    tmp = tempfile.mkdtemp(prefix="t379flash-")
    ld = bytearray(open(loader, "rb").read()); ld[0x20:0x24] = b"UART"
    # the loader's L receive buffer (0x13000, ~24 KiB before it runs into its own state) is moved to DDR
    # so that a whole flash block of an FS image fits in one packet
    ld[0x8d8:0x8dc] = ld[0x45c0:0x45c4] = struct.pack("<I", int(os.environ.get("T379_BUF", "0x20400000"), 0))
    lp = os.path.join(tmp, "loader.bin"); open(lp, "wb").write(ld)
    img = bytearray(b"\xff" * (PS * PAGES))
    for b in BAD:                           # factory bad-block marks, found by the loader's own scan
        for p in (0, 1): img[(b * 64 + p) * PS + 2048:(b * 64 + p + 1) * PS] = bytes(64)
    open(out, "wb").write(img)
    sock = os.path.join(tmp, "uart.sock")
    q = subprocess.Popen([qemu, "-M", "t379", "-display", "none", "-monitor", ("unix:/tmp/t379mon.sock,server,nowait" if os.environ.get("T379_DEBUG") else "none"),
        "-global", "pnx67xx-nfi.file=" + out, "-global", "pnx67xx-nfi.persist=on", "-global", "pnx67xx-nfi.dfu=on",
        "-device", "loader,file=%s,addr=0,cpu-num=0" % lp,
        "-serial", "unix:%s,server,nowait" % sock] + os.environ.get("T379_QEMU_ARGS", "").split(), stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        u = Link(sock)
        assert u.cmd(b"V", reply=5) == b"7.2.4", "unexpected loader version"
        u.cmd(b"S", 0xC1300000); u.cmd(b"D", 1, reply=36); u.tx(MCFG); u.rx(1)
        u.cmd(b"I", 0, 2, reply=4); bbt = u.cmd(b"I", 0x2D, 2, reply=184)
        print("bad blocks found by the loader:", [(1 << 32) - w for w in struct.unpack("<46I", bbt)[2:] if 0xFFFFF801 < w < 0xFFFFFFFF])
        u.cmd(b"=", 0)
        for off, size in ERASE: u.cmd(b"S", off); u.cmd(b"E", size)
        u.cmd(b"S", 0xC310008C); u.cmd(b"G", 0, reply=4)
        def write(off, data, mode, p1=1, a0=0):
            u.cmd(b"A", a0, mode); u.cmd(b"P", p1); u.cmd(b"S", off)
            # the UART loader receives each L packet into a fixed ~24 KiB RAM buffer, so a long
            # image is sent as consecutive 16 KiB packets; the flash address advances by itself
            # FS images are 2112-byte main+spare pages; with `A 1 0xF2` one L must hold whole pages
            # and must not cross a 64-page flash block, so they go one block (135168 bytes) at a time
            CH = 2112 if mode == 0xF2 else CHUNK
            for i in range(0, len(data), CH):
                c = data[i:i + CH]
                if i and os.environ.get("T379_RESEEK"): u.cmd(b"S", off + i)
                u.tx(b"L" + struct.pack("<I", len(c))); u.tx(c); u.tx(struct.pack("<I", crc32(c)))
                if i + CH < len(data):
                    r = u.rx(1, 300); assert r == b"O", "write rejected (reply %r at +%#x)" % (r, i)
            assert u.rx(1) == b"O", "write rejected"
        for name, f, off, mode in PARTS:
            if name in os.environ.get("T379_SKIP", "").split(","): continue
            data = open(os.path.join(fw, f), "rb").read(); t = time.time()
            write(off, data, mode, a0=1 if mode == 0xF2 else 0)
            print("%-8s %#9x %9d bytes  %5.0fs" % (name, off, len(data), time.time() - t), flush=True)
        u.cmd(b"S", 0); u.cmd(b"E", 0x20000)
        boot = open(os.path.join(fw, "T379UV.bootnand"), "rb").read().ljust(0x20000, b"\xff")
        write(0, boot, 0, p1=0)
        u.tx(b"N" + struct.pack("<II", 0x2D, 0x200)); u.rx(1)
        u.tx(b"C\x00"); time.sleep(1)
    finally:
        if os.environ.get("T379_HOLD"): time.sleep(int(os.environ["T379_HOLD"]))
        q.terminate(); q.wait()
    if "--no-first-boot" not in a:
        print("first boot (full reset) ...", flush=True)
        subprocess.run([qemu, "-M", "t379", "-no-reboot", "-icount", "shift=3,sleep=off",
                        "-global", "pnx67xx-i2c-pmu.onkey-held=on", "-global", "pnx67xx-nfi.file=" + out,
                        "-global", "pnx67xx-nfi.persist=on", "-display", "none", "-serial", "none", "-monitor", "none"],
                       stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=1800)
    print("wrote", out)

if __name__ == "__main__":
    main()
