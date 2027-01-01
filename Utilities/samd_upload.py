# PlatformIO post script for SAMD21 droids (D-O, BB-8): keeps LibBB's FlashStore (stored parameters, pairing)
# across firmware uploads.
#
# - PlatformIO's bossac upload erases the whole flash ("--erase"), the store included (see below: not solved yet).
# - The firmware must end below the store (BB_STORAGE_SIZE bytes at the top of the flash, LibBB BBFlashStore.cpp).
#   PlatformIO's own size check compares against the whole flash (262,144 bytes on the MKR WiFi 1010) and forgets the
#   8 KB bootloader, so this script checks the real limit and fails the build if the firmware would reach the store.
#
# Use: extra_scripts = post:../Utilities/samd_upload.py
Import("env")
import os

FLASH_SIZE = 0x40000
BOOTLOADER = 0x2000

# DON'T upload without "--erase" (tested on D-O 2026-12-29): neither bossac 1.7.0 nor 1.9.1 erases the rows it
# writes on a SAMD21, so the verify fails and the firmware is left half-written; bossac 1.9.1 with --offset also
# wrote over the (unprotected) bootloader, which then needed an SWD programmer. Keeping the store across uploads needs
# read store -> erase + write -> write store back, with bossac 1.7.0 (PlatformIO's) only: not done yet.

def storage_size():
    for d in env.get("CPPDEFINES", []):
        if isinstance(d, (tuple, list)) and d[0] == "BB_STORAGE_SIZE":
            return int(str(d[1]), 0)
    return 2048   # LibBB's default

def check_size(source, target, env):
    path = str(target[0])
    size = os.path.getsize(path)
    limit = FLASH_SIZE - BOOTLOADER - storage_size()
    print("Firmware %d bytes, limit %d (flash minus bootloader minus %d bytes of settings store): %d free"
          % (size, limit, storage_size(), limit - size))
    if size > limit:
        os.remove(path)   # so that nothing uploads it
        env.Exit(1)

env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", check_size)
