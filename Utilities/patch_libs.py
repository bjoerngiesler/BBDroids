# Pre-build script for the MKR WiFi 1010 droids (D-O, BB-8): trims two libraries in .pio/libdeps so that the firmware
# fits into the flash. In platformio.ini: extra_scripts = pre:../Utilities/patch_libs.py
# PlatformIO installs lib_deps before pre: scripts run, so this works on a fresh checkout too.
# Each patch is idempotent; if a library changed so that a patch no longer applies, the build goes on with a warning
# (and may then run out of flash).
#
# 1. Dynamixel2Arduino: model tables for the X series only (D-O: XL430, XL330; BB-8: XM430), -3.9 KB flash.
#    Its utility/config.h sets ENABLE_ACTUATOR_* without #ifndef, so build flags can't do this.
#    Packet buffer 256 instead of 1024 bytes (heap): plenty for sync reads/writes of a handful of servos.
# 2. SAMD_PWM: the timer compare value was computed in double precision (pulls in ~3 KB of soft-float double
#    code). Integer arithmetic instead, exact for F_CPU = 48 MHz.

Import("env")
import os
import re

libdeps = os.path.join(env.subst("$PROJECT_LIBDEPS_DIR"), env.subst("$PIOENV"))

def patch(relpath, func, what):
    path = os.path.join(libdeps, relpath)
    if not os.path.isfile(path):
        print(f"patch_libs: WARNING: {relpath} not found, {what} not patched")
        return
    with open(path) as f:
        text = f.read()
    new = func(text)
    if new is None:
        print(f"patch_libs: WARNING: {relpath} has changed, {what} not patched")
    elif new != text:
        with open(path, "w") as f:
            f.write(new)
        print(f"patch_libs: {what}: patched")

def dynamixel_config(text):
    # every ENABLE_ACTUATOR_<model> that is not an X-series model -> 0
    pat = re.compile(r"^(#define ENABLE_ACTUATOR_(?!X)\w+\s+)1\b", re.M)
    if "ENABLE_ACTUATOR_XL430" not in text:
        return None
    text = pat.sub(r"\g<1>0", text)
    old = "#define DEFAULT_DXL_BUF_LENGTH       1024"
    new = "#define DEFAULT_DXL_BUF_LENGTH       256 // patched by BBDroids/Utilities/patch_libs.py (was 1024)"
    if old in text:
        text = text.replace(old, new)
    elif new not in text:
        return None
    return text

def samd_pwm(text):
    old = "_compareValue = (uint32_t)( F_CPU / (_prescaler / (period / 1000000.0))) - 1;"
    new = "_compareValue = (uint32_t)((F_CPU / 1000000UL) * period / _prescaler) - 1; // patched by BBDroids/Utilities/patch_libs.py"
    if old in text:
        return text.replace(old, new)
    if new in text:
        return text
    return None

patch(os.path.join("Dynamixel2Arduino", "src", "utility", "config.h"), dynamixel_config,
      "Dynamixel2Arduino X-series only, 256 byte buffer")
patch(os.path.join("SAMD_PWM", "src", "SAMD_PWM.h"), samd_pwm, "SAMD_PWM integer prescaler maths")
