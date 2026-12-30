"""The live picture: H.264 over RTP, as ground stations get it, or a film from a file."""
from __future__ import annotations

import os
import pathlib
import tempfile
import threading
import time

import cv2

SDP = "v=0\no=- 0 0 IN IP4 {host}\ns=-\nc=IN IP4 {host}\nt=0 0\nm=video {port} RTP/AVP 96\na=rtpmap:96 H264/90000\n"
# Shows a picture at once instead of collecting some first. Every decoding thread holds one back too: with 16 of them it was 0.6 s behind.
OPTIONS = "protocol_whitelist;file,rtp,udp|fflags;nobuffer|flags;low_delay|probesize;32000|analyzeduration;0|reorder_queue_size;0"


class Live:
    """Keeps the newest picture only: one that waited in a queue shows where somebody was."""

    def __init__(self, port=5600, host="127.0.0.1"):
        self.port, self.host = port, host
        self.picture, self.at, self.n = None, 0.0, 0
        self.fresh, self.running = threading.Condition(), True
        threading.Thread(target=self._run, daemon=True).start()

    def close(self):
        self.running = False

    def _run(self):
        with tempfile.TemporaryDirectory() as d:
            sdp = pathlib.Path(d) / "live.sdp"
            sdp.write_text(SDP.format(host=self.host, port=self.port))
            os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = OPTIONS
            while self.running:
                video = cv2.VideoCapture(str(sdp), cv2.CAP_FFMPEG, [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 5000, cv2.CAP_PROP_READ_TIMEOUT_MSEC, 2000,
                                                                       cv2.CAP_PROP_N_THREADS, 1])
                while self.running:
                    ok, picture = video.read()
                    if not ok:
                        break
                    with self.fresh:
                        self.picture, self.at, self.n = picture, time.monotonic(), self.n + 1
                        self.fresh.notify_all()
                video.release()
                time.sleep(0.1)

    def next(self, after: int, timeout_s=0.5):
        """(number, picture, when it came) of the newest one after number `after`, or None."""
        with self.fresh:
            if not self.fresh.wait_for(lambda: self.n > after, timeout_s):
                return None
            return self.n, self.picture, self.at


def film(path, rate=None):
    """(seconds, picture) of a file. `rate`: pictures a second for a bare .h264, which does not tell."""
    video = cv2.VideoCapture(str(path))
    if not video.isOpened():
        raise OSError(f"cannot read {path}")
    rate, n = rate or video.get(cv2.CAP_PROP_FPS) or 30, 0
    while True:
        ok, picture = video.read()
        if not ok:
            return
        yield n / rate, picture
        n += 1
