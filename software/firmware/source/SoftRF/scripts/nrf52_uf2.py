# PlatformIO post-build script: convert firmware.hex to a UF2 file for the
# Adafruit nRF52 UF2 bootloader (family 0xADA52840).
#
# The UF2 is named after the env and the SoftDevice it needs, e.g.
#   SoftRF-nrf52-s140v7.uf2, SoftRF-t-echo-blink-s140v6.uf2
# The SoftDevice comes from the image's start address, not from the board
# JSON, so the name cannot disagree with the linker script. A 6.1.1 image
# (0x26000) copied to a 7.3.0 board overwrites the end of its SoftDevice.
#
# The DFU package firmware.zip (built by the platform, used by
# `pio run -t upload`) is kept and copied to SoftRF-<same name>.zip.
#
# Also usable by hand:
#   python scripts/uf2conv.py .pio/build/<env>/firmware.hex -c -f 0xADA52840 -o out.uf2

import glob
import os
import shutil
import sys
from os.path import basename, join

Import("env")  # noqa: F821 -- provided by SCons

APP_START_SD = {0x26000: "s140v6", 0x27000: "s140v7"}


def hex_start_address(hex_path):
    """Lowest address in an Intel HEX file."""
    base, lowest = 0, None
    with open(hex_path) as f:
        for line in f:
            if not line.startswith(":"):
                continue
            count, addr, rtype = int(line[1:3], 16), int(line[3:7], 16), int(line[7:9], 16)
            if rtype == 0x04:
                base = int(line[9:13], 16) << 16
            elif rtype == 0x02:
                base = int(line[9:13], 16) << 4
            elif rtype == 0x00 and count:
                a = base + addr
                lowest = a if lowest is None else min(lowest, a)
    return lowest


def start_address(hex_path):
    """SoftRF-<env>[-s140vN] and the app start address, from the image."""
    start = hex_start_address(hex_path)
    sd = APP_START_SD.get(start)
    if sd is None:
        sys.exit(f"nrf52_uf2: unexpected start address 0x{start:X} in {hex_path}")
    return start


def hex_to_uf2(source, target, env):

    hex_path = target[0].get_abspath()
    #build_dir = os.path.dirname(hex_path)
    start = start_address(hex_path)
    name = env.subst("$PROGNAME")
    project_dir = env.subst("$PROJECT_DIR")

    dest = join(project_dir, f"{name}.hex")
    shutil.copyfile(hex_path, dest)
    print(f"Copied {hex_path} to {dest}")

    uf2_path = join(project_dir, f"{name}.uf2")

    # remove older UF2s (incl. the former firmware.uf2) so only the right one is there
    #for old in glob.glob(join(build_dir, "*.uf2")):
    #    os.remove(old)

    uf2conv = join(env.subst("$PROJECT_DIR"), "scripts", "uf2conv.py")
    env.Execute(
        env.VerboseAction(
            f'"{sys.executable}" "{uf2conv}" "{hex_path}" -c -f 0xADA52840 -o "{uf2_path}"',
            f"Generating {basename(uf2_path)} (app at 0x{start:X})",
        )
    )



def copy_dfu_zip(source, target, env):
    zip_path = target[0].get_abspath()
    #build_dir = os.path.dirname(zip_path)
    name = env.subst("$PROGNAME")
    #for old in glob.glob(join(build_dir, "SoftRF-*.zip")):
    #    os.remove(old)
    project_dir = env.subst("$PROJECT_DIR")
    dest = join(project_dir, f"{name}.ota.zip")
    shutil.copyfile(zip_path, dest)
    print(f"Copied {zip_path} to {dest}")


env.AddPostAction("$BUILD_DIR/${PROGNAME}.hex", hex_to_uf2)  # noqa: F821
env.AddPostAction("$BUILD_DIR/${PROGNAME}.zip", copy_dfu_zip)  # noqa: F821
