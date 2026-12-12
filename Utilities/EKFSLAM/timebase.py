"""One time base for camera and telemetry.

Both sources stamp their data with their own clocks: the droid each telemetry frame (16-bit milliseconds, in
"$TF"), the camera each image (X-Timestamp in the MJPEG stream; the HeadCam firmware also X-Droid-Time, the
droid's clock, synchronised over I2C). Their data reach the laptop late by a varying amount (radio, Wi-Fi,
USB). ClockMap maps a remote clock to the laptop's: the smallest observed (arrival - stamp) is the remote
clock's offset plus the shortest transmission delay. That takes the varying part out; a constant part remains
(--latency).

ReorderBuffer then hands the events to the filter in the order they happened, not in the order they arrived,
so an observation meets the pose the droid had when the image was taken.
"""

import heapq
import http.client
import itertools
import time
from collections import deque
from urllib.parse import urlparse


class ClockMap:
    """Remote clock (s) -> laptop clock (time.monotonic(), s), by the minimum delay over a sliding window.

    The window (default 30 s) lets the estimate follow the drift between the two quartz clocks.
    """

    def __init__(self, window=30.0):
        self.window = window
        self.samples = deque()        # (arrival, arrival - stamp), offsets kept increasing (a monotonic queue)
        self.count = 0

    def add(self, stamp, arrival):
        off = arrival - stamp
        while self.samples and self.samples[-1][1] >= off:
            self.samples.pop()
        self.samples.append((arrival, off))
        while self.samples[0][0] < arrival - self.window:
            self.samples.popleft()
        self.count += 1

    @property
    def offset(self):
        return self.samples[0][1] if self.samples else None

    def to_local(self, stamp):
        return stamp + self.samples[0][1]


class Unwrap:
    """A wrapping counter (e.g. 16-bit milliseconds) -> a continuous one."""

    def __init__(self, modulus=65536):
        self.m = modulus
        self.last = None
        self.base = 0

    def __call__(self, v):
        if self.last is not None and v < self.last - self.m // 2:
            self.base += self.m
        self.last = v
        return self.base + v

    def near(self, v_full, reference):
        """A full-width value of the same clock (e.g. the camera's 32-bit droid time) as an unwrapped value
        close to `reference` (an unwrapped one)."""
        d = (v_full - reference) % self.m
        if d >= self.m // 2:
            d -= self.m
        return reference + d


class MJPEGReader:
    """Reads a multipart MJPEG stream (ESP32 CameraWebServer, HeadCam) and keeps each part's headers, which
    OpenCV's VideoCapture throws away. Yields (jpeg bytes, headers (lower-case keys), arrival time)."""

    def __init__(self, url, timeout=5.0):
        u = urlparse(url)
        self.conn = http.client.HTTPConnection(u.hostname, u.port or 80, timeout=timeout)
        self.conn.request('GET', u.path or '/')
        self.resp = self.conn.getresponse()
        if self.resp.status != 200:
            raise RuntimeError(f'{url}: HTTP {self.resp.status}')
        ctype = self.resp.getheader('Content-Type', '')
        if 'multipart' not in ctype:
            raise RuntimeError(f'{url}: not an MJPEG stream ({ctype})')

    def __iter__(self):
        r = self.resp
        while True:
            # skip to the part's headers (boundary line and blank lines before them)
            headers = {}
            line = r.readline()
            if not line:
                return
            while line.strip() == b'' or line.startswith(b'--'):
                line = r.readline()
                if not line:
                    return
            while line.strip():
                k, _, v = line.decode(errors='replace').partition(':')
                headers[k.strip().lower()] = v.strip()
                line = r.readline()
            n = int(headers.get('content-length', 0))
            if n <= 0:
                continue
            data = r.read(n)
            yield data, headers, time.monotonic()

    def close(self):
        self.conn.close()


class ReorderBuffer:
    """Holds events for `hold` seconds and releases them sorted by time. Late events (older than what was
    already released) still go out, at once, so nothing is lost."""

    def __init__(self, hold=0.3):
        self.hold = hold
        self.heap = []
        self.seq = itertools.count()
        self.released = -float('inf')
        self.late = 0

    def push(self, events):
        for e in events:
            if e[0] < self.released:
                self.late += 1
            heapq.heappush(self.heap, (e[0], next(self.seq), e))

    def pop(self, now):
        out = []
        while self.heap and self.heap[0][0] <= now - self.hold:
            t, _, e = heapq.heappop(self.heap)
            self.released = max(self.released, t)
            out.append(e)
        return out
