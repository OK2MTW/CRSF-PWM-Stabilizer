#!/usr/bin/env python3
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""Build the stabilizer firmware, optionally package a release.

The bootloader is not built here: bootloader/fcbl-X.Y.Z.bin is the released
binary of the FCBL project (https://github.com/OK2MTW/FCBL), deployed by its
tools/deploy.py.

  python tools/build.py              # firmware/build/mstab.bin
  python tools/build.py --release    # + dist/ with the release files

Needs arm-none-eabi-gcc (Arm GNU Toolchain) in PATH. On Windows the xPack GCC
installed with the Arduino STM32 core is found automatically.

Release files (dist/):
  mstab-X.Y.Z-stlink.bin   full image for ST-Link, written at 0x08000000
                           (bootloader + application; first installation)
  mstab-X.Y.Z.bin          application only, for updates from the transmitter
                           (msfw.lua) or over the cable (iobl.py), at 0x08003000
  transmitter-en-X.Y.Z.zip / transmitter-cs-X.Y.Z.zip
                           SD card content: SCRIPTS/ + FIRMWARE/mstab-X.Y.Z.bin
  SHA256SUMS.txt
"""
import glob, hashlib, os, re, shutil, subprocess, sys, zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BL_ADDR, APP_ADDR, SETTINGS_ADDR = 0x08000000, 0x08003000, 0x0800F800
CFLAGS = ['-mcpu=cortex-m0plus', '-mthumb', '-Os', '-g', '-Wall', '-Wextra', '-ffreestanding',
          '-fno-builtin', '-ffunction-sections', '-fdata-sections', '-nostdlib']


def gcc_bin():
    g = shutil.which('arm-none-eabi-gcc')
    if g:
        return os.path.dirname(g)
    la = os.environ.get('LOCALAPPDATA', '')
    cand = sorted(glob.glob(os.path.join(la, 'Arduino15', 'packages', 'STMicroelectronics', 'tools',
                                         'xpack-arm-none-eabi-gcc', '*', 'bin')), reverse=True)
    if cand:
        return cand[0]
    sys.exit('arm-none-eabi-gcc not found - install the Arm GNU Toolchain and add it to PATH')


def tool(b, name):
    return os.path.join(b, 'arm-none-eabi-' + name)


def build(b, d, name, ld, sources):
    out = os.path.join(ROOT, d, 'build')
    os.makedirs(out, exist_ok=True)
    elf = os.path.join(out, name + '.elf')
    cmd = [tool(b, 'gcc')] + CFLAGS + ['-T', os.path.join(ROOT, d, ld), '-Wl,--gc-sections',
                                       '-Wl,-Map=' + os.path.join(out, name + '.map'), '-o', elf] + sources + ['-lgcc']
    subprocess.run(cmd, check=True)
    binf = os.path.join(out, name + '.bin')
    subprocess.run([tool(b, 'objcopy'), '-O', 'binary', elf, binf], check=True)
    subprocess.run([tool(b, 'size'), elf], check=True)
    return open(binf, 'rb').read()


def bootloader():
    """Released FCBL binary deployed from the FCBL project (never built here)."""
    f = sorted((p for p in glob.glob(os.path.join(ROOT, 'bootloader', 'fcbl-*.bin'))
                if re.search(r'fcbl-\d+\.\d+\.\d+\.bin$', p)),
               key=lambda p: tuple(int(x) for x in re.search(r'fcbl-(\d+)\.(\d+)\.(\d+)\.bin$', p).groups()))
    if not f:
        sys.exit('bootloader/fcbl-X.Y.Z.bin missing - deploy it from the FCBL project (tools/deploy.py)')
    data = open(f[-1], 'rb').read()
    print('bootloader %s, %d B' % (os.path.basename(f[-1]), len(data)))
    return data


def version():
    h = open(os.path.join(ROOT, 'firmware', 'board.h'), encoding='utf-8').read()
    v = [re.search(r'#define FW_VERSION_%s\s+(\d+)' % k, h).group(1) for k in ('MAJ', 'MIN', 'PAT')]
    return '.'.join(v)


def main():
    b = gcc_bin()
    bl = bootloader()
    app = build(b, 'firmware', 'mstab', 'app.ld', sorted(glob.glob(os.path.join(ROOT, 'firmware', '*.c'))))
    assert len(bl) <= APP_ADDR - BL_ADDR - 2048, 'bootloader too big'
    assert len(app) <= SETTINGS_ADDR - APP_ADDR, 'firmware too big'
    if '--release' not in sys.argv:
        return
    v = version()
    dist = os.path.join(ROOT, 'dist')
    shutil.rmtree(dist, ignore_errors=True)
    os.makedirs(dist)
    # full image: bootloader, 0xFF up to the application (incl. the request page), application
    full = bl + b'\xFF' * (APP_ADDR - BL_ADDR - len(bl)) + app
    files = {'mstab-%s-stlink.bin' % v: full, 'mstab-%s.bin' % v: app}
    for n, data in files.items():
        open(os.path.join(dist, n), 'wb').write(data)
    for lang in ('en', 'cs'):
        zn = os.path.join(dist, 'transmitter-%s-%s.zip' % (lang, v))
        src = os.path.join(ROOT, 'transmitter', lang)
        with zipfile.ZipFile(zn, 'w', zipfile.ZIP_DEFLATED) as z:
            for f in sorted(glob.glob(os.path.join(src, 'SCRIPTS', '**', '*.lua'), recursive=True)):
                z.write(f, os.path.relpath(f, src).replace(os.sep, '/'))
            z.writestr('FIRMWARE/mstab-%s.bin' % v, app)
    with open(os.path.join(dist, 'SHA256SUMS.txt'), 'w', newline='\n') as s:
        for n in sorted(os.listdir(dist)):
            if n != 'SHA256SUMS.txt':
                s.write('%s  %s\n' % (hashlib.sha256(open(os.path.join(dist, n), 'rb').read()).hexdigest(), n))
    print('release %s in %s' % (v, dist))
    for n in sorted(os.listdir(dist)):
        print('  %-32s %7d B' % (n, os.path.getsize(os.path.join(dist, n))))


if __name__ == '__main__':
    main()
