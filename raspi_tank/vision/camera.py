"""Camera capture + processing. The latest frame is JPEG-encoded once and shared by all viewers."""
import logging
import threading
import time

import cv2

from raspi_tank.config import camera as camera_conf
from raspi_tank.vision.processor import FrameProcessor

log = logging.getLogger('Camera')


class Picamera2Source:
    def __init__(self, conf=camera_conf):
        from picamera2 import Picamera2
        self.cam = Picamera2()
        config = self.cam.create_video_configuration(
            main={'size': tuple(conf['resolution']), 'format': 'RGB888'},
            controls={'FrameRate': conf['framerate']})
        self.cam.configure(config)
        self.cam.start()
        self.swap = conf.get('swap_red_blue', False)
        log.info('Using Picamera2 %s', conf['resolution'])

    def read(self):
        frame = self.cam.capture_array()
        return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR) if self.swap else frame

    def close(self):
        self.cam.stop()
        self.cam.close()


class OpenCVSource:
    def __init__(self, index=0, conf=camera_conf):
        self.cap = cv2.VideoCapture(index)
        w, h = conf['resolution']
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        if not self.cap.isOpened():
            raise RuntimeError('no camera at index %d' % index)
        log.info('Using cv2.VideoCapture(%d)', index)

    def read(self):
        ok, frame = self.cap.read()
        return frame if ok else None

    def close(self):
        self.cap.release()


def open_camera_source():
    for factory in (Picamera2Source, OpenCVSource):
        try:
            return factory()
        except Exception as e:
            log.warning('%s not available: %s', factory.__name__, e)
    log.error('No camera available: video disabled')
    return None


class CameraWorker:
    def __init__(self, source, conf=camera_conf):
        self.source = source
        self.conf = conf
        self.processor = FrameProcessor(conf)
        self._stopped = False
        self._lock = threading.Lock()
        self.frame = None
        self.annotated_frame = None
        self._jpeg = None
        self.frame_id = 0
        self.fps = 0.0
        self._encode_period = 1.0 / conf.get('stream_fps', 20)

    def start(self):
        if self.source is None:
            return
        log.info('CameraWorker started')
        last_encode = 0.0
        n, t0 = 0, time.monotonic()
        quality = [cv2.IMWRITE_JPEG_QUALITY, self.conf.get('jpeg_quality', 70)]
        while not self._stopped:
            try:
                frame = self.source.read()
                if frame is None:
                    time.sleep(0.05)
                    continue
                annotated = self.processor.analyze(frame)
                now = time.monotonic()
                n += 1
                if now - t0 >= 1.0:
                    self.fps, n, t0 = n / (now - t0), 0, now
                jpeg = None
                if now - last_encode >= self._encode_period:
                    ok, buf = cv2.imencode('.jpg', annotated, quality)
                    jpeg = buf.tobytes() if ok else None
                    last_encode = now
                with self._lock:
                    self.frame = frame
                    self.annotated_frame = annotated
                    if jpeg is not None:
                        self._jpeg = jpeg
                        self.frame_id += 1
                if self.conf.get('show_window', False):
                    cv2.imshow('RaspiTank', annotated)
                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        break
            except Exception:
                log.exception('Camera error')
                time.sleep(0.2)
        try:
            self.source.close()
            if self.conf.get('show_window', False):
                cv2.destroyAllWindows()
        except Exception:
            pass
        log.info('CameraWorker stopped')

    def get_jpeg(self):
        """(frame_id, jpeg bytes) of the latest encoded frame."""
        with self._lock:
            return self.frame_id, self._jpeg

    def get_latest_annotated_frame(self):
        with self._lock:
            return None if self.annotated_frame is None else self.annotated_frame.copy()

    def stop(self):
        self._stopped = True
