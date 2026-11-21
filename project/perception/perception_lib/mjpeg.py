"""MJPEG stream splitter and JPEG decoding for the ESP32-CAM (VS-1).

Claude-written (2026-11-20). The firmware's /stream sends
multipart/x-mixed-replace parts. Rather than trusting the boundary and
Content-Length headers, the splitter cuts on the JPEG start (FF D8) and end
(FF D9) markers, which works for any MJPEG server.
"""

from __future__ import annotations

import io

import numpy as np

SOI = b"\xff\xd8"
EOI = b"\xff\xd9"


class MjpegSplitter:
    """Feed raw bytes, get back complete JPEG frames."""

    def __init__(self, max_buffer: int = 2_000_000):
        self.buf = bytearray()
        self.max_buffer = max_buffer

    def feed(self, data: bytes) -> list[bytes]:
        self.buf += data
        frames = []
        while True:
            start = self.buf.find(SOI)
            if start < 0:
                # Keep a possible half marker at the end.
                self.buf = self.buf[-1:] if self.buf.endswith(b"\xff") else bytearray()
                break
            end = self.buf.find(EOI, start + 2)
            if end < 0:
                if start > 0:
                    del self.buf[:start]
                if len(self.buf) > self.max_buffer:
                    self.buf.clear()          # garbage: start over
                break
            frames.append(bytes(self.buf[start:end + 2]))
            del self.buf[:end + 2]
        return frames


def decode_jpeg(data: bytes, gray: bool = True) -> np.ndarray:
    """JPEG bytes -> uint8 array (H, W) if gray, else (H, W, 3) RGB."""
    from PIL import Image
    with Image.open(io.BytesIO(data)) as im:
        return np.asarray(im.convert("L" if gray else "RGB"))
