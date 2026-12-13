# QEMU-T379

[![Stock OS running on QEMU Windows](./images/qemu-t379-win.png)]

[![Stock OS running on QEMU Ubuntu](./images/qemu-t379-linux.png)]

[![Linux port running on QEMU Ubuntu](./images/qemu-t379-linux2.png)]


This is a fork of QEMU from commit [20c0565](https://github.com/qemu/qemu/commit/20c0565dea3cafee2ac9f1e9e28b4ee2b1df7746) which adds the [Samsung Gravity TXT](https://lpcwiki.miraheze.org/wiki/Samsung_Gravity_TXT) as an emulation target.

Information and specifications about the phone itself can be found on the LPCWiki page linked above, but to keep things simple:
* ST-Ericsson PNX6710, ARM926EJ-S core with a top speed of 416 MHz
* 240 × 320 TFT panel, 16-bit color (65,536 colors)
* 256 MB of NAND flash storage
* 128 MB of DDR RAM
* microSDHC expansion slot

## Why make this?
To aid in potential future modification efforts that can be tested on a virtual (emulated) phone, rather than wasting numbered NAND write cycles on a decade-old feature phone. Moreover, it's just one of many reasons to preserve feature and other legacy phone firmware. You get to play around without the physical phone being in your hands!

### What can I do with it?
If you are interested in trying to make firmware modifications, the possibilities are endless, but if not:
* Use it as a convoluted desktop clock that you have to "wake up" (no "backlight always on" option, smh)
* Play the built-in J2ME demo games exactly how the original phone would process them
* Run Adobe Flash SWF files in the phone's preloaded browser
* Test potentially dangerous secret dial codes without risk of crashing or bricking a real phone
* Read the output of the UART console which normally requires a specially-made microUSB cable
* Use the Linux port for this phone without needing the real device, including app testing (port files will be available on a separate repo eventually, please be patient!)
### What works?
* The stock OS boots up and all of the **No SIM Mode** features work as intended. Keep reading if you wish to learn more.
* The Linux port for the phone boots up, shows the bootlog on both the screen and whatever you set as the -serial source
* Passing a FAT32-formatted image file to `-drive` makes the card show up in the stock OS. It doesn't have to strictly be FAT32 in the Linux port, of course.
* Keyboard keys mapped to virtual keypad buttons
* Simulated connection/disconnection of both a charging cable and USB data cable
* Simulated slide up/down events, which rotates the display

### What doesn't work and why?
* **Anything that uses the DSPs on the chipset does not work and may not ever work.** This includes audio playback and anything to do with the phone's radio. TL;DR: the Real16025 DSP does not have any publicly available documentation, and without even knowing what instruction set nor architecture the DSP uses, all bets are off. *Supposedly* it is based off of the earlier DSP16000, which does have available datasheets, but I'm not about to sit here and try to wire that up in the hopes it is "compatible enough" (at least not yet, it would be a great value add, I admit).
* SIM card: I know what UART it is wired to, I just can't halt the phone during key initialization steps with RIFF Box. My J-Link clone conveniently decided to stop working entirely, so what I have is what I have. Due to this, HTML pages do not show up.. :(
* Camera: the app at least opens, but no frames get pushed, and halted phone dumps were inconclusive.
* Anything that uses the image/video acceleration blocks of the SoC: don't expect crunchy 3GPs to open. Even if they did, they'd likely freeze trying to interact with the stubbed audio DSP.
* Phone's IMEI and other network details are zeroed out, and this is a side effect of the real flasher erasing those parts of the flash chip. It doesn't particularly matter since there is no network for the phone to connect to, but I'll still point it out.
* Last updated frame stays on screen: not necessarily something that "doesn't work", but I imagine people will ask about it. If the clock stops updating, press one of the keys. Unfortunately the stock OS has no option for keeping the backlight on indefinitely.

### What are the controls?

**Arrow keys** - same as real phone

**Backspace** - End button

**Enter** or **Home** - "OK"

**F1** - left softkey

**F2** - right softkey

**F7** - insert or remove headphones (no visual indicator, but both stock OS and Linux can "see" that)

**F8** - insert or remove USB cable (just decorative right now)

**F10** - insert or remove charger

**F11** - insert or remove SD card

**F12** - slide up or down

**Keyboard numbers** - same as real phone

**Numpad asterisk** - same as real phone

**Numpad /** - # symbol on phone

### Can you emulate other PNX67xx phones with this?
Not necessarily without modification. Chipset agnostic stuff such as the memory controller, timers, DMA, VDE, and so on should carry over, but there's absolutely no guarantee. Expect to do some tweaking of your own if this is your goal (but do show your results!)

I did try to "flash" other phone firmwares by passing the files through to `pnx_flash.py`, without changing any NAND info:

* SGH-A667: flashed fine, but never booted. This is essentially AT&T's take on the Gravity TXT, so that kind of surprised me.
* SGH-C414: flashed fine, but never booted.

## Quick Setup
Follow this if you are new to GitHub and just want the dang EXE. Head to [the Releases section](https://github.com/oldphonepreservation/qemu-t379/releases) to find the files mentioned here.

### Linux
I built the app binary using Ubuntu 22.04, so it should run on that and later versions of Debian-like distros at minimum.

Download **qemu-system-arm** and place it somewhere.

Before anything, ensure the binary is executable:

    chmod +x qemu-system-arm

Download **stockNAND.img** and place it somewhere. It can be in the same folder as the binary itself, if you'd like. 

To run the stock OS with persistent NAND off (think "immutable filesystem"):

     ./qemu-system-arm -M t379 -icount shift=3,sleep=off -global pnx67xx-i2c-pmu.onkey-held=on -global pnx67xx-nfi.file='/path/to/stockNAND.img' -display sdl -serial stdio

Add `-global pnx67xx-nfi.persist=on` if you want NAND writes to go straight to stockNAND.img or your NAND dump of choice. This can cause bootloops if you close QEMU while the phone is in the middle of writing something, so make a backup of stockNAND.img and be careful!

Add `-drive file='/path/to/card.img',if=sd,format=raw` to add an SD card image. The stock OS officially supports up to 32 GB microSDHC cards, it might be able to "read" more than that in the Linux port, but I haven't tested this. I wouldn't count on the real phone to be able to see SDXC cards.

To run the Linux port:

    ./qemu-system-arm -M t379 -kernel '/path/to/Image' -dtb '/path/to/t379.dtb'

This does not take a NAND image, as the Linux port does not currently do NAND writing. If you'd like to ensure 100% accuracy, you can use the patched LCDACT card hook firmware and "flash" that to a NAND image (will be available soon). It should be functionally identical otherwise, though.

### Windows
Built on Windows 10, so it should run there and on Windows 11.

Download **qemu-t379-win.zip** and unzip it somewhere. Don't place it on your desktop without a subfolder, as there are a lot of mingw64 runtime DLLs included.

Download **stockNAND.img** and place it somewhere. It can be in the same folder as the EXE itself, if you'd like. 

To run the stock OS with persistent NAND off:

    qemu-system-arm.exe -M t379 -icount shift=3,sleep=off -global pnx67xx-i2c-pmu.onkey-held=on -global pnx67xx-nfi.file="/path/to/stockNAND.img" -display sdl -serial stdio

Add `-global pnx67xx-nfi.persist=on` if you want NAND writes to go straight to stockNAND.img or your NAND dump of choice. This can cause bootloops if you close QEMU while the phone is in the middle of writing something, so make a backup of stockNAND.img and be careful!

Add `-drive file='/path/to/card.img',if=sd,format=raw` to add an SD card image. The stock OS officially supports up to 32 GB cards, it might be able to "read" more than that in the Linux port, but I haven't tested this. I wouldn't count on the real phone to be able to see SDXC cards.

To run the Linux port:

    qemu-system-arm.exe -M t379 -kernel "/path/to/Image" -dtb "/path/to/t379.dtb"

This does not take a NAND image, as the Linux port does not currently do NAND writing. If you'd like to ensure 100% accuracy, you can use the patched LCDACT card hook firmware and "flash" that to a NAND image. It should be functionally identical otherwise, though.

## Build It Yourself

Being that this is a QEMU fork, [be sure to see their own documentation for complete build steps.](https://www.qemu.org/docs/master/devel/build-environment.html) The README here will only contain the same commands I used so you can copy-paste them, *after* you install the required dependencies.

### Linux

Clone the repo either with `git clone` or by downloading the ZIP file.

Once in the source's directory, configure the build for a Linux host:


    ./configure --target-list=arm-softmmu,arm-linux-user,aarch64-softmmu,aarch64-linux-user --enable-slirp --python=/usr/bin/python3.12

If you don't want to use Python 3.12, omit the `--python` lines. I had to do that on my Ubuntu 22.04 system, as it kept finding the system Python and complaining that it was too old.

From here, start the build:

    cd build && ninja qemu-system-arm

### Windows

Make sure you set up MSYS2 first, per the official QEMU "Setup build environment" page!

Clone the repo either with `git clone` or by downloading the ZIP file.

Once in the source's directory, configure the build for a Windows host:

    ./configure --target-list=arm-softmmu,aarch64-softmmu --enable-slirp

From here, start the build:

    cd build
    ninja qemu-system-arm.exe

## Flash It Yourself (Linux only)

If you don't want to use the pre-made stockNAND.img file, you can use either `t379_flash.py` or `pnx_flash.py` in the **pnx67xx-tools** subfolder to "flash" the phone to a blank NAND image, just like a real Gravity TXT would in DFU mode. Make sure both files are in the same place, as `pnx_flash.py` makes use of `t379_flash.py`.

Simply point `pnx_flash.py` to an unzipped folder containing the Gravity TXT's original firmware files and DFU loader:

    python3 pnx_flash.py (/path/to/fw/folder) NAND.img -ptt (/path/to/fw.ptt) --loader T379_DFU.bin --qemu (/path/to/qemu/binary)

The emulated phone does this over the UART interface, which is quite slow (~15 minutes in my testing). Expect to wait a while!
