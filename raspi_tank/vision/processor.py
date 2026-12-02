"""Frame processing: QR decoding (every N frames) and optional edge thumbnail."""
import logging
import time

import cv2

from raspi_tank.config import camera as camera_conf

log = logging.getLogger('Processor')

QR_HOLD_S = 3.0


class FrameProcessor:
    def __init__(self, conf=camera_conf):
        self.conf = conf
        self.qr_detector = cv2.QRCodeDetector()
        self.last_qr_data = None
        self._qr_t = 0.0
        self._qr_pts = None
        self._n = 0

    def analyze(self, frame):
        """Return the annotated frame (drawn in place)."""
        self._n += 1
        every = max(1, self.conf.get('qr_every_n_frames', 5))
        now = time.monotonic()
        if self._n % every == 0:
            try:
                data, points, _ = self.qr_detector.detectAndDecode(frame)
            except cv2.error:
                data, points = None, None
            if data:
                self.last_qr_data, self._qr_t = data, now
                self._qr_pts = points.astype(int).reshape((-1, 2)) if points is not None else None
        if self.last_qr_data and now - self._qr_t > QR_HOLD_S:
            self.last_qr_data, self._qr_pts = None, None
        if self._qr_pts is not None:
            cv2.polylines(frame, [self._qr_pts], isClosed=True, color=(80, 220, 120), thickness=2)

        if self.conf.get('overlay_edges', False):
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            edges = cv2.Canny(gray, 50, 150)
            h, w = frame.shape[:2]
            th, tw = h // 4, w // 4
            frame[0:th, 0:tw] = cv2.cvtColor(cv2.resize(edges, (tw, th)), cv2.COLOR_GRAY2BGR)
        return frame
