#!/usr/bin/env python3
"""
pnx_flash.py - build a NAND image for a PNX67xx Samsung phone from its firmware package, driven by the
package's own partition table (.ptt), by running the phone's flash loader in QEMU.

It is t379_flash.py with the hardcoded partition list replaced by the .ptt: partition names, ids (= the
loader's "mode"), file names, flash offsets and erase ranges all come from that file, so any firmware
package that ships one can be planned, checked and (if its loader and NAND geometry match) flashed.

  pnx_flash.py --ptt X.ptt --list [FWDIR]                 analyse only: table, gaps/overlaps, files found, sizes
  pnx_flash.py FWDIR OUT.img --ptt X.ptt --loader DFU.bin    flash into a new image and do the first boot

FWDIR is the unpacked firmware package (file names are matched case-insensitively and with "\\" read as "/").
Without --ptt the first *.ptt found in FWDIR is used.  Needs t379_flash.py next to this script (UART link,
CRC, the T379 device configuration) and the t379 QEMU machine for the real flashing.

What the .ptt decides:
  - partition#NN sections in numeric order are flashed in that order; only those with a partition_path are
    written and erased (sysv, sysv_bk and other volumes without a file stay empty, the phone formats them)
  - partition_id is sent as the loader's mode (0x11 LCDACT, 0x12 raw images, 0x13/0x15 update areas, 0x19 code,
    0xF1/0xF2/0xF3 file-system images in 2112-byte main+spare pages); partition_offset/partition_size give
    the flash address and the erase range
  - BootNand= / SWboot= names the boot block, written last at offset 0 (first 0x20000 bytes)
What it cannot know (options): NAND geometry (--pages, guessed from the highest partition end), factory bad
blocks (--bad), the loader's device configuration packet (--mcfg HEX, default = the T379's), and which loader
binary to use (--loader).  Other models may need these and a different first-boot procedure: treat
the output for anything but the T379 as an experiment.  Env: as t379_flash.py (T379_TRACE, T379_SKIP, ...).
"""
import os, re, struct, subprocess, sys, tempfile, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from t379_flash import Link, crc32, PS, BAD as T379_BAD, MCFG as T379_MCFG, CHUNK   # noqa: E402

BLOCK = 0x20000                      # 64 pages x 2048 bytes
FS_PAGE = 2112
MODE_NAMES = {0x11: "lcdact", 0x12: "raw", 0x13: "update-ua", 0x15: "delta", 0x16: "ua-picture", 0x18: "ua-flag",
              0x19: "code/lfs", 0xF1: "fs", 0xF2: "fs", 0xF3: "fs"}


# ------------------------------------------------------------------------------------------------ .ptt
def _val(s):
    s = s.split(";", 1)[0].strip()             # ';' starts a comment, also after a value
    return s.strip('"')

def _hex(s):
    s = s.strip().rstrip(";").strip()
    if s.startswith("{"):
        return s
    return int(s, 16)                          # "All Data in Hexadecimal": 0x prefix optional

def parse_ptt(path):
    """-> (header dict, [partition dict ...], [exception partition dict ...]); numbers are ints."""
    hdr, parts, exc, cur = {}, [], [], None
    for raw in open(path, errors="replace"):
        line = raw.strip()
        if not line or line.startswith(";"):
            continue
        m = re.match(r"\[(partition|exception_partition)#(\w+)\]", line)
        if m:
            cur = {"num": int(m.group(2), 10), "kind": m.group(1)}
            (parts if m.group(1) == "partition" else exc).append(cur)
            continue
        if line.startswith("[partition_table_config_end]"):
            cur = None
            continue
        if line.startswith("[partition_table_config_start]"):
            cur = hdr
            continue
        if "=" not in line:
            continue
        k, v = line.split("=", 1)
        k, v = k.strip(), _val(v)
        if k in ("partition_name", "partition_path", "BootNand", "SWboot"):
            cur_val = v
        elif k == "number_of_partition" or k == "number_of_exception_partition":
            cur_val = int(v, 10)               # the one decimal field
        elif k == "device_public_key_modulus":
            cur_val = "<%d-byte modulus>" % v.count("0x")
        else:
            try:
                cur_val = _hex(v)
            except ValueError:
                cur_val = v
        (cur if cur is not None else hdr)[k] = cur_val
    return hdr, parts, exc

def boot_name(hdr):
    for k in ("BootNand", "SWboot"):
        if k in hdr:
            return hdr[k]
    return None

def find_file(fw, rel):
    """case-insensitive lookup of a (possibly backslash-separated) package path"""
    cur = fw
    for comp in rel.replace("\\", "/").split("/"):
        try:
            names = os.listdir(cur)
        except OSError:
            return None
        hit = next((n for n in names if n.lower() == comp.lower()), None)
        if hit is None:
            return None
        cur = os.path.join(cur, hit)
    return cur if os.path.isfile(cur) else None

def plan(parts):
    """partitions that are flashed: those with a file, in partition number order"""
    return [p for p in sorted(parts, key=lambda p: p["num"]) if p.get("partition_path")]

def geometry_pages(parts, exc=()):
    end = max([p["partition_offset"] + p["partition_size"] for p in list(parts) + list(exc)] or [0])
    size = 1 << 26
    while size < end:
        size <<= 1
    return size // 2048                        # pages of 2048 data bytes (a 2112-byte page on flash)

def analyse(hdr, parts, exc, fw=None):
    out, warn = [], []
    allp = sorted(parts, key=lambda p: p["partition_offset"])
    out.append("boot block : %s   (layout %s.%s)" % (boot_name(hdr), hdr.get("SWboot_layout_major_version", hdr.get("bootnand_major_version", "?")),
               hdr.get("SWboot_layout_minor_version", hdr.get("bootnand_minor_version", "?"))))
    if hdr.get("number_of_partition") not in (None, len(parts)):
        warn.append("header says %s partitions, found %d" % (hdr["number_of_partition"], len(parts)))
    out.append("%-3s %-8s %-4s %-10s %10s %10s  %-10s %s" % ("#", "name", "id", "kind", "offset", "size", "end", "file"))
    prev_end, prev = 0, None
    for p in allp:
        o, s = p["partition_offset"], p["partition_size"]
        f = p.get("partition_path", "")
        note = ""
        if fw and f:
            fp = find_file(fw, f)
            if fp is None:
                note = "  MISSING"
            else:
                n = os.path.getsize(fp)
                eff = n // FS_PAGE * 2048 if p["partition_id"] & 0xF0 == 0xF0 else n
                if p["partition_id"] & 0xF0 == 0xF0 and n % FS_PAGE:
                    warn.append("%s: size %d is not a multiple of %d (2112-byte pages)" % (p["partition_name"], n, FS_PAGE))
                note = "  [%d bytes]" % n
                if eff > s:
                    warn.append("%s: file needs %#x bytes of flash, partition is %#x" % (p["partition_name"], eff, s))
        if o % BLOCK or s % BLOCK:
            warn.append("%s: offset/size %#x/%#x not aligned to the %#x erase block" % (p["partition_name"], o, s, BLOCK))
        if prev is not None and o < prev_end:
            warn.append("%s (%#x) overlaps %s (ends %#x)" % (p["partition_name"], o, prev["partition_name"], prev_end))
        out.append("%02d  %-8s %#04x %-10s %#10x %#10x  %#10x %s%s" % (
            p["num"], p["partition_name"], p["partition_id"], MODE_NAMES.get(p["partition_id"], "?"), o, s, o + s,
            f.replace("\\", "/") or "(no file: left empty)", note))
        prev_end, prev = max(prev_end, o + s), p
    for e in exc:
        out.append("exc %-8s      %-10s %#10x %#10x  %#10x (exception: not flashed)" % (
            e.get("partition_name", "?"), "", e.get("partition_offset", 0), e.get("partition_size", 0),
            e.get("partition_offset", 0) + e.get("partition_size", 0)))
    out.append("flash needed ~%d MiB -> assumed NAND of %d pages (%d MiB)" % (
        prev_end >> 20, geometry_pages(parts, exc), geometry_pages(parts, exc) * 2048 >> 20))
    return out, warn


# ------------------------------------------------------------------------------------------------ flashing
def flash(fw, outimg, loader, parts, hdr, qemu, pages, bad, mcfg, strict):
    todo = []
    for p in plan(parts):
        fp = find_file(fw, p["partition_path"])
        if fp is None:
            msg = "%s: file %s not in the package" % (p["partition_name"], p["partition_path"])
            if strict:
                sys.exit(msg)
            print("warning:", msg, "- skipped", flush=True)
            continue
        todo.append((p, fp))
    bn = boot_name(hdr)
    bootfile = find_file(fw, bn) if bn else None
    if not bootfile:
        sys.exit("boot block %r not found in the package" % bn)

    tmp = tempfile.mkdtemp(prefix="pnxflash-")
    ld = bytearray(open(loader, "rb").read()); ld[0x20:0x24] = b"UART"
    ld[0x8d8:0x8dc] = ld[0x45c0:0x45c4] = struct.pack("<I", int(os.environ.get("T379_BUF", "0x20400000"), 0))
    lp = os.path.join(tmp, "loader.bin"); open(lp, "wb").write(ld)
    img = bytearray(b"\xff" * (PS * pages))
    for b in bad:
        for pg in (0, 1):
            img[(b * 64 + pg) * PS + 2048:(b * 64 + pg + 1) * PS] = bytes(64)
    open(outimg, "wb").write(img)
    sock = os.path.join(tmp, "uart.sock")
    q = subprocess.Popen([qemu, "-M", "t379", "-display", "none", "-monitor", "none",
        "-global", "pnx67xx-nfi.file=" + outimg, "-global", "pnx67xx-nfi.persist=on", "-global", "pnx67xx-nfi.dfu=on",
        "-device", "loader,file=%s,addr=0,cpu-num=0" % lp,
        "-serial", "unix:%s,server,nowait" % sock] + os.environ.get("T379_QEMU_ARGS", "").split(),
        stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        u = Link(sock)
        # the first byte can arrive before the loader has enabled its UART receiver and is then lost:
        # ask again until the version comes back
        for _ in range(40):
            u.tx(b"V")
            try:
                ver = u.rx(5, 5)
                break
            except OSError:
                continue
        else:
            sys.exit("the loader does not answer")
        print("loader version:", ver, flush=True)
        u.cmd(b"S", 0xC1300000); u.cmd(b"D", 1, reply=36); u.tx(mcfg); u.rx(1)
        u.cmd(b"I", 0, 2, reply=4); bbt = u.cmd(b"I", 0x2D, 2, reply=184)
        print("bad blocks found by the loader:", [(1 << 32) - w for w in struct.unpack("<46I", bbt)[2:] if 0xFFFFF801 < w < 0xFFFFFFFF])
        u.cmd(b"=", 0)
        for p, _ in todo:
            u.cmd(b"S", p["partition_offset"]); u.cmd(b"E", p["partition_size"])
        u.cmd(b"S", 0xC310008C); u.cmd(b"G", 0, reply=4)

        def write(off, data, mode, p1=1, a0=0):
            u.cmd(b"A", a0, mode); u.cmd(b"P", p1); u.cmd(b"S", off)
            CH = FS_PAGE if mode & 0xF0 == 0xF0 else CHUNK
            for i in range(0, len(data), CH):
                c = data[i:i + CH]
                u.tx(b"L" + struct.pack("<I", len(c))); u.tx(c); u.tx(struct.pack("<I", crc32(c)))
                if i + CH < len(data):
                    r = u.rx(1, 300); assert r == b"O", "write rejected (reply %r at +%#x)" % (r, i)
            assert u.rx(1) == b"O", "write rejected"

        skip = os.environ.get("T379_SKIP", "").split(",")
        for p, fp in todo:
            if p["partition_name"] in skip:
                continue
            data = open(fp, "rb").read(); t = time.time(); mode = p["partition_id"]
            write(p["partition_offset"], data, mode, a0=1 if mode & 0xF0 == 0xF0 else 0)
            print("%-8s %#9x %9d bytes  %5.0fs" % (p["partition_name"], p["partition_offset"], len(data), time.time() - t), flush=True)
        u.cmd(b"S", 0); u.cmd(b"E", BLOCK)
        write(0, open(bootfile, "rb").read().ljust(BLOCK, b"\xff"), 0, p1=0)
        u.tx(b"N" + struct.pack("<II", 0x2D, 0x200)); u.rx(1)
        u.tx(b"C\x00"); time.sleep(1)
    finally:
        q.terminate(); q.wait()


def main():
    a = sys.argv[1:]
    def opt(name, default=None):
        return a[a.index(name) + 1] if name in a else default
    ptt = opt("--ptt")
    pos = [x for i, x in enumerate(a) if not x.startswith("--") and (i == 0 or a[i - 1] not in
           ("--ptt", "--loader", "--qemu", "--pages", "--bad", "--mcfg"))]
    if "--list" in a:
        fw = pos[0] if pos else None
        if not ptt and fw:
            ptt = next((os.path.join(fw, f) for f in sorted(os.listdir(fw)) if f.lower().endswith(".ptt")), None)
        if not ptt:
            sys.exit(__doc__)
        hdr, parts, exc = parse_ptt(ptt)
        out, warn = analyse(hdr, parts, exc, fw)
        print("\n".join(out))
        for w in warn:
            print("warning:", w)
        return
    if len(pos) < 2 or not opt("--loader"):
        sys.exit(__doc__)
    fw, outimg = pos[0], pos[1]
    ptt = ptt or next((os.path.join(fw, f) for f in sorted(os.listdir(fw)) if f.lower().endswith(".ptt")), None)
    if not ptt:
        sys.exit("no .ptt given and none in " + fw)
    hdr, parts, exc = parse_ptt(ptt)
    out, warn = analyse(hdr, parts, exc, fw)
    print("\n".join(out))
    for w in warn:
        print("warning:", w)
    pages = int(str(opt("--pages", geometry_pages(parts, exc))), 0)
    bad = tuple(int(x) for x in opt("--bad", ",".join(map(str, T379_BAD))).split(",") if x)
    mcfg = bytes.fromhex(opt("--mcfg")) if opt("--mcfg") else T379_MCFG
    if pages != 131072 and not opt("--mcfg"):
        print("warning: NAND of %d pages but the T379 device configuration is used (give --mcfg)" % pages)
    flash(fw, outimg, opt("--loader"), parts, hdr, opt("--qemu", "qemu-system-arm"), pages, bad, mcfg, "--strict" in a)
    if "--no-first-boot" not in a:
        print("first boot (full reset) ...", flush=True)
        subprocess.run([opt("--qemu", "qemu-system-arm"), "-M", "t379", "-no-reboot", "-icount", "shift=3,sleep=off",
                        "-global", "pnx67xx-i2c-pmu.onkey-held=on", "-global", "pnx67xx-nfi.file=" + outimg,
                        "-global", "pnx67xx-nfi.persist=on", "-display", "none", "-serial", "none", "-monitor", "none"],
                       stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=1800)
    print("wrote", outimg)

if __name__ == "__main__":
    main()
