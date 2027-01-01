#!/usr/bin/env python3
"""LZSS images for SNU's bootloader on the MKR WiFi 1010 / Nano 33 IoT (/fs/UPDATE.BIN.LZSS).

The Wi-Fi module's file system has room for only about 185 KB, less than a droid firmware.bin, so updates over Wi-Fi
go compressed. Format, from SNU's NiNaBoot (ArduinoCore-samd libraries/SNU/extras/NiNaBoot):
  header (20 bytes, little endian): len = file size - 8, crc32 over everything after the first 8 bytes,
  magic 0x23418054 (MKR WiFi 1010; Nano 33 IoT 0x23418057), 8 bytes version (only the compression bit is set);
  then Okumura's LZSS (EI 11, EJ 4, P 1: 2 KB ring buffer starting with spaces at N-F) of the whole firmware.bin.
The bootloader checks length, CRC and magic, erases the flash from 0x6000 to the end (the settings store too),
decompresses and writes everything after the first 16 KB (SNU itself) from 0x6000 on.

    ota_lzss.py firmware.bin out.lzss       writes the image and checks it by decoding it again
"""
import struct, sys, zlib

EI, EJ, P = 11, 4, 1
N = 1 << EI
F = (1 << EJ) + 1
MAGIC = {"mkrwifi1010": 0x23418054, "nano33iot": 0x23418057}
SNU_SIZE = 0x4000


class _Bits:
    def __init__(self):
        self.out = bytearray(); self.buf = 0; self.mask = 128
    def bit(self, b):
        if b: self.buf |= self.mask
        self.mask >>= 1
        if self.mask == 0:
            self.out.append(self.buf); self.buf = 0; self.mask = 128
    def bits(self, x, n):
        for i in range(n - 1, -1, -1): self.bit((x >> i) & 1)
    def flush(self):
        if self.mask != 128: self.out.append(self.buf)
        return bytes(self.out)


def _longest_matches(data):
    """For every position the longest match (length, source position): 2..F bytes, at most N-F back."""
    n = len(data); maxdist = N - F
    heads = {}
    res = [(0, 0)] * n
    for pos in range(n):
        if pos + 2 < n:
            key = data[pos:pos + 3]
            lst = heads.get(key)
            best_len, best_pos = 0, 0
            if lst:
                lim = min(F, n - pos)
                for cand in reversed(lst):
                    if pos - cand > maxdist: break
                    l = 3
                    while l < lim and data[cand + l] == data[pos + l]: l += 1
                    if l > best_len:
                        best_len, best_pos = l, cand
                        if l == lim: break
                while lst and pos - lst[0] > maxdist: lst.pop(0)
                lst.append(pos)
            else:
                heads[key] = [pos]
            if best_len < 3 and pos + 1 < n:      # 2-byte match: the previous byte pair
                pass
            res[pos] = (best_len, best_pos)
    return res


def compress(data):
    """LZSS as the bootloader decodes it, optimally parsed (literal 9 bits, match 16 bits; matches 3..17 bytes up
    to N-F back, never into the initial spaces)."""
    n = len(data)
    m = _longest_matches(data)
    INF = 1 << 60
    cost = [0] * (n + 1); choice = [0] * n
    for pos in range(n - 1, -1, -1):
        best = 9 + cost[pos + 1]; ch = 1
        L = m[pos][0]
        for l in range(3, L + 1):
            c = 16 + cost[pos + l]
            if c < best: best = c; ch = l
        cost[pos] = best; choice[pos] = ch
    w = _Bits(); pos = 0
    while pos < n:
        l = choice[pos]
        if l == 1:
            w.bit(1); w.bits(data[pos], 8)
        else:
            w.bit(0); w.bits((m[pos][1] + N - F) & (N - 1), EI); w.bits(l - 2, EJ)
        pos += l
    return w.flush()


def decompress(comp):
    """Mirror of NiNaBoot's lzss_decode() (getbit / EOF handling included)."""
    buf = bytearray(b" " * (N - F) + bytes(F)) ; r = N - F
    out = bytearray(); bitpos = [0]; total = len(comp) * 8
    def getbit(k):
        if bitpos[0] + k > total:   # the bootloader returns EOF when it runs out of bytes in the middle
            bitpos[0] = total; return None
        x = 0
        for _ in range(k):
            byte = comp[bitpos[0] >> 3]; x = (x << 1) | ((byte >> (7 - (bitpos[0] & 7))) & 1); bitpos[0] += 1
        return x
    while True:
        c = getbit(1)
        if c is None: break
        if c:
            c = getbit(8)
            if c is None: break
            out.append(c); buf[r] = c; r = (r + 1) & (N - 1)
        else:
            i = getbit(EI); 
            if i is None: break
            j = getbit(EJ)
            if j is None: break
            for k in range(j + 2):
                c = buf[(i + k) & (N - 1)]; out.append(c); buf[r] = c; r = (r + 1) & (N - 1)
    return bytes(out)


def make_image(firmware, board="mkrwifi1010"):
    # The bootloader skips the first 16 KB of the decoded image (SNU itself, already on the board): zeros there
    # compress to almost nothing.
    firmware = bytes(SNU_SIZE) + firmware[SNU_SIZE:]
    comp = compress(firmware)
    dec = decompress(comp)
    # The bootloader writes the decoded bytes after the first 16 KB; trailing bits of the last byte may decode to
    # extra bytes, which land in erased flash after the image: harmless, but check the image itself exactly.
    if dec[:len(firmware)] != firmware:
        raise RuntimeError("LZSS check failed: decoding doesn't give the firmware back")
    version = bytes([0x40, 0, 0, 0, 0, 0, 0, 0])    # header_version 0, compression 1
    body = struct.pack("<I", MAGIC[board]) + version + comp
    img = struct.pack("<II", len(body), zlib.crc32(body) & 0xffffffff) + body
    check_header(img, board)
    return img


def check_header(img, board="mkrwifi1010"):
    """The bootloader's checks (NiNaBoot.ino), in its order: len == file size - 8, CRC32 over the len bytes after
    the first 8, magic number. (2026-12-31: a len off by 4 made the droid take the image for a plain one, and the
    bootloader wrote the compressed bytes as firmware.)"""
    ln, crc, magic = struct.unpack("<III", img[:12])
    if ln != len(img) - 8:
        raise RuntimeError(f"header len {ln}, file size - 8 is {len(img) - 8}")
    if crc != zlib.crc32(img[8:8 + ln]) & 0xffffffff:
        raise RuntimeError("header CRC32 doesn't match")
    if magic != MAGIC[board]:
        raise RuntimeError(f"magic {magic:08x}, expected {MAGIC[board]:08x}")


if __name__ == "__main__":
    fw = open(sys.argv[1], "rb").read()
    img = make_image(fw)
    open(sys.argv[2], "wb").write(img)
    print(f"{sys.argv[1]}: {len(fw)} bytes -> {sys.argv[2]}: {len(img)} bytes ({100*len(img)/len(fw):.0f} %)")
