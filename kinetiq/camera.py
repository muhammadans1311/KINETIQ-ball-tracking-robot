"""MJPEG transport: one reader, one latest JPEG slot, bounded parser and retries."""
from dataclasses import dataclass
import threading
import time
import urllib.request

SOI, EOI = b'\xff\xd8', b'\xff\xd9'

class JpegParser:
    def __init__(self, maximum):
        self.maximum = maximum
        self.buffer = bytearray()

    def feed(self, chunk):
        self.buffer.extend(chunk)
        frames = []
        while self.buffer:
            start = self.buffer.find(SOI)
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == b'\xff' else b''
                break
            if start:
                del self.buffer[:start]
            end = self.buffer.find(EOI, 2)
            nested = self.buffer.find(SOI, 2)
            if nested >= 0 and (end < 0 or nested < end):
                del self.buffer[:nested]
                continue
            if end >= 0:
                if end + 2 <= self.maximum:
                    frames.append(bytes(self.buffer[:end+2]))
                del self.buffer[:end+2]
                continue
            if len(self.buffer) > self.maximum:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == b'\xff' else b''
            break
        return frames

@dataclass(frozen=True)
class Snapshot:
    jpeg: bytes | None
    sequence: int
    received_at: float
    status: str
    error: str
    reconnects: int

class CameraReader:
    def __init__(self, config, opener=None):
        self.config = config
        # Local LAN requests should never be sent through an environment proxy.
        self.opener = opener or urllib.request.build_opener(urllib.request.ProxyHandler({})).open
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._snapshot = Snapshot(None, 0, 0., 'IDLE', '', 0)
        self._thread = None

    def snapshot(self):
        with self._lock:
            return self._snapshot

    def _update(self, *, status, error='', jpeg=None, reconnect=False):
        with self._lock:
            old = self._snapshot
            self._snapshot = Snapshot(jpeg, old.sequence + int(jpeg is not None),
                time.monotonic() if jpeg is not None else 0., status, error,
                old.reconnects + int(reconnect))

    def start(self):
        if self._thread is not None:
            raise RuntimeError('CameraReader instances are single-use')
        self._thread = threading.Thread(target=self._read, name='kinetiq-camera', daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=self.config.timeout_s + 0.5)

    def _read(self):
        while not self._stop.is_set():
            self._update(status='CONNECTING')
            try:
                req = urllib.request.Request(self.config.url, headers={'User-Agent':'KINETIQ/0.1','Accept':'*/*'})
                with self.opener(req, timeout=self.config.timeout_s) as response:
                    if getattr(response, 'status', 200) != 200:
                        raise ConnectionError(f'HTTP {response.status}')
                    parser = JpegParser(self.config.max_jpeg_bytes)
                    reader = getattr(response, 'read1', response.read)
                    self._update(status='WAITING FOR FRAME')
                    while not self._stop.is_set():
                        chunk = reader(8192)
                        if not chunk:
                            raise ConnectionError('Camera closed stream')
                        for jpeg in parser.feed(chunk):
                            self._update(status='CONNECTED', jpeg=jpeg)
            except Exception as exc:
                if not self._stop.is_set():
                    self._update(status='RECONNECTING', error=str(exc), reconnect=True)
                    self._stop.wait(self.config.reconnect_s)
        self._update(status='STOPPED')
