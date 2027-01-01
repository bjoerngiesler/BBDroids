#!/usr/bin/env python3
"""Firmware update over Wi-Fi for droids with LibBB's WifiServer (MKR WiFi 1010, e.g. D-O).

    wifi_update.py <droid-ip> <firmware.bin> [--port 80] [--console-port 23]

Compresses firmware.bin (LZSS, see ota_lzss.py: the Wi-Fi module's file system holds only ~185 KB), serves it over
HTTP from this computer, connects to the droid's Wi-Fi console and sends "wifi update <url> <size> <crc32>". The
droid's Wi-Fi module downloads the file into its own flash, the droid checks size and CRC32, copies its settings
store to the module and restarts; SNU's bootloader then installs it (~30 s), and the droid comes back with the new
firmware, writes its settings back and restarts once more. Nothing is installed if the download is incomplete or the
checksum doesn't match. --plain sends firmware.bin uncompressed (only for images up to ~180 KB).

This computer must be on the droid's network (its access point, or the network the droid joined). The droid refuses
while its drive is on. The firmware on the droid must already have the update code (BB_WIFI_UPDATE): the first one
goes on over USB. firmware.bin is in .pio/build/<env>/ after "pio run".
"""

import argparse
import functools
import http.server
import os
import socket
import sys
import threading
import time
import re
import tempfile
import zlib


def local_ip_towards(ip):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((ip, 9))  # no packet is sent; only picks the interface
        return s.getsockname()[0]
    finally:
        s.close()


class QuietHandler(http.server.SimpleHTTPRequestHandler):
    served = threading.Event()

    def log_message(self, fmt, *args):
        print(f"  HTTP: {self.address_string()} {fmt % args}")

    def do_GET(self):
        super().do_GET()
        QuietHandler.served.set()


class Console:
    """The droid's Wi-Fi console (telnet, one client at a time)."""
    def __init__(self, ip, port, timeout=10):
        self.con = socket.create_connection((ip, port), timeout=timeout)
        self.con.settimeout(0.5)
        self.con.sendall(b"\r\n")  # the Wi-Fi module reports a client only once it has sent something
        time.sleep(0.5)
        self.drain(0.5)

    def drain(self, secs):
        end = time.time() + secs
        while time.time() < end:
            try:
                if not self.con.recv(4096): break
            except socket.timeout:
                pass

    def command(self, cmd, until, fail=(), secs=120, echo=True):
        """Sends cmd, returns the text up to and including a line containing one of until (None if fail or time)."""
        self.con.sendall((cmd + "\r\n").encode())
        text, end = "", time.time() + secs
        while time.time() < end:
            try:
                chunk = self.con.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not chunk:
                break   # the droid restarted
            s = chunk.decode(errors="replace").replace("\r", "")
            if echo:
                sys.stdout.write(s); sys.stdout.flush()
            text += s
            if any(u in text for u in until): return text
            if any(f in text for f in fail): return None
        return None

    def close(self):
        self.con.close()


def dump_store(con):
    """The droid's settings store ("wifi storedump"), or None."""
    text = con.command("wifi storedump", ["store end"], ["Unknown", "Not available"], secs=20, echo=False)
    if text is None: return None
    rows = {}
    for line in text.splitlines():
        m = re.match(r"store ([0-9a-f]{4}) ([0-9a-f]+)$", line.strip())
        if m: rows[int(m.group(1), 16)] = bytes.fromhex(m.group(2))
    return b"".join(rows[k] for k in sorted(rows))


def wait_for_droid(ip, port, secs):
    end = time.time() + secs
    while time.time() < end:
        try:
            c = Console(ip, port, timeout=3)
            return c
        except OSError:
            time.sleep(2)
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("droid", help="the droid's IP address (\"wifi status\" on its console shows it)")
    ap.add_argument("firmware", help="firmware.bin")
    ap.add_argument("--port", type=int, default=80, help="HTTP port on this computer (default 80)")
    ap.add_argument("--console-port", type=int, default=23, help="the droid's console port (default 23)")
    ap.add_argument("--plain", action="store_true", help="send firmware.bin uncompressed (UPDATE.BIN)")
    args = ap.parse_args()

    workdir = tempfile.mkdtemp()
    fw = open(args.firmware, "rb").read()
    if args.plain:
        name, data = "firmware.bin", fw
    else:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import ota_lzss
        name, data = "firmware.lzss", ota_lzss.make_image(fw)
        print(f"{args.firmware}: {len(fw)} bytes, compressed {len(data)} bytes")
        if len(data) > 184 * 1024:
            print("Warning: more than ~184 KB may not fit into the Wi-Fi module's file system.")
    open(os.path.join(workdir, name), "wb").write(data)
    size, crc = len(data), zlib.crc32(data) & 0xffffffff

    me = local_ip_towards(args.droid)
    handler = functools.partial(QuietHandler, directory=workdir)
    httpd = http.server.ThreadingHTTPServer(("0.0.0.0", args.port), handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    base = f"http://{me}:{args.port}"

    con = Console(args.droid, args.console_port)
    store = None
    if not args.plain:
        # A compressed install erases the settings store (pairing, parameters): keep a copy here.
        store = dump_store(con)
        if store is None:
            print("The droid can't dump its settings store (older firmware?). Update NOT applied."); return 1
        if len(store) not in (1024, 2048, 4096) or store[:2] != b"\x5f\xbb":
            print(f"Settings store dump looks wrong ({len(store)} bytes). Update NOT applied."); return 1
        open(os.path.join(workdir, "store.bin"), "wb").write(store)
        open(os.path.join(os.path.dirname(os.path.abspath(args.firmware)), "settings-backup.bin"), "wb").write(store)
        print(f"Settings store saved ({len(store)} bytes, also as settings-backup.bin next to the firmware).")

    print(f"> wifi update {base}/{name} {size} {crc:08x}")
    text = con.command(f"wifi update {base}/{name} {size} {crc:08x}", ["Restarting"],
                       ["not applied", "failed", "Switch the drive off", "Unknown", "Failure"], secs=180)
    con.close()
    if text is None:
        if not QuietHandler.served.is_set():
            print("\nThe droid never fetched the file: is this computer reachable from the droid's network, and port "
                  f"{args.port} free (--port)?")
        print("\nUpdate NOT applied.")
        httpd.shutdown(); return 1

    print("\nInstalling (the bootloader takes ~30 s for a compressed image)...")
    time.sleep(10)
    con = wait_for_droid(args.droid, args.console_port, 180)
    if con is None:
        print("The droid didn't come back within 3 minutes."); httpd.shutdown(); return 1
    print("The droid is back.")
    if store is not None and dump_store(con) == store:
        print("\nSettings store unchanged by the install: nothing to restore.")
    elif store is not None:
        scrc = zlib.crc32(store) & 0xffffffff
        # The droid restarts right after "Settings restored. Restarting.", often before that line gets out: so the
        # result is checked by reading the store again.
        con.command(f"wifi storeload {base}/store.bin {scrc:08x}", ["Restarting"], ["failed", "Unknown", "Failure"], secs=60)
        con.close()
        time.sleep(5)
        con = wait_for_droid(args.droid, args.console_port, 90)
        now = dump_store(con) if con is not None else None
        if now != store:
            print("\nRestoring the settings FAILED: the droid runs the new firmware, maybe with default settings. "
                  "The old settings are in settings-backup.bin."); httpd.shutdown(); return 1
        print("\nSettings restored and checked.")
    con.close()
    httpd.shutdown()
    print("\nDone: new firmware" + (" with the old settings." if store is not None else "."))
    return 0


if __name__ == "__main__":
    sys.exit(main())
