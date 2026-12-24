"""Optional live adapters. Capture drains independently into a one-frame slot."""
from __future__ import annotations

from dataclasses import dataclass
import queue
import threading
import time


@dataclass
class Frame:
    rgb: object
    captured_ns: int
    seq: int
    timestamp_quality: str
    source: str


def latest_put(slot: queue.Queue, item):
    try:
        slot.put_nowait(item)
    except queue.Full:
        try:
            slot.get_nowait()
        except queue.Empty:
            pass
        slot.put_nowait(item)


class PiCameraSource:
    def __init__(self, width=640, height=480, fps=30):
        import cv2
        from libcamera import Transform
        from picamera2 import Picamera2
        self.cv2 = cv2
        self.camera = Picamera2()
        config = self.camera.create_video_configuration(
            main={"size": (width,height), "format": "RGB888"},
            # The Module 3 is mounted upside down on the wrist.
            transform=Transform(hflip=True, vflip=True),
            controls={"FrameRate": fps}, buffer_count=4, queue=False,
        )
        self.camera.configure(config)
        # Camera Module 3 supports autofocus; leave other cameras usable.
        if "AfMode" in self.camera.camera_controls:
            from libcamera import controls
            self.camera.set_controls({"AfMode": controls.AfModeEnum.Continuous})
        self.camera.start()

    def read(self, seq):
        request = self.camera.capture_request()
        try:
            bgr = request.make_array("main")
            metadata = request.get_metadata()
            now = time.monotonic_ns()
            # Metadata uses a boot-relative nanosecond clock. Check its alignment
            # rather than silently treating an incompatible clock as fresh.
            sensor = int(metadata.get("SensorTimestamp", 0))
            captured = sensor - int(metadata.get("ExposureTime",0))*1000
            quality = "sensor_start_of_frame_minus_exposure"
            if not 0 <= now-captured < 2_000_000_000:
                captured, quality = now, "host_receipt_upper_bound"
            # Picamera2 RGB888 produces B,G,R byte order (official manual).
            rgb = self.cv2.cvtColor(bgr, self.cv2.COLOR_BGR2RGB)
        finally:
            request.release()
        return Frame(rgb,captured,seq,quality,"picamera2")

    def close(self):
        self.camera.stop()
        self.camera.close()


class OpenCVSource:
    def __init__(self, value, width=640, height=480, fps=30, is_file=False):
        import cv2
        self.cv2 = cv2
        self.cap = cv2.VideoCapture(value)
        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError(f"Cannot open OpenCV source: {value}")
        self.is_file = is_file
        self.period = 0.0
        self.next_frame = time.monotonic()
        if is_file:
            actual_fps = self.cap.get(cv2.CAP_PROP_FPS)
            self.period = 1/(actual_fps if actual_fps and actual_fps > 0 else fps)
        else:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT,height)
            self.cap.set(cv2.CAP_PROP_FPS,fps)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE,1)  # Best effort, backend dependent.

    def read(self, seq):
        if self.period:
            time.sleep(max(0,self.next_frame-time.monotonic()))
            self.next_frame += self.period
        ok, bgr = self.cap.read()
        if not ok:
            if self.is_file:
                return None
            raise RuntimeError("Camera frame read failed")
        captured = time.monotonic_ns()
        rgb = self.cv2.cvtColor(bgr,self.cv2.COLOR_BGR2RGB)
        return Frame(rgb,captured,seq,"host_decode_time" if self.is_file else "host_receipt_upper_bound", "video_file" if self.is_file else "opencv_camera")

    def close(self):
        self.cap.release()


class LiveWorkers:
    """A blocked inference never blocks the main process freshness heartbeat."""
    def __init__(self, source, estimator):
        self.source, self.estimator = source, estimator
        self.frames, self.results = queue.Queue(1), queue.Queue(1)
        self.stop_event, self.capture_done, self.done = threading.Event(), threading.Event(), threading.Event()
        self.error = None
        self.capture_thread = threading.Thread(target=self._capture,daemon=True,name="camera-latest")
        self.inference_thread = threading.Thread(target=self._infer,daemon=True,name="pose-inference")

    def _capture(self):
        try:
            seq = 0
            while not self.stop_event.is_set():
                frame = self.source.read(seq)
                if frame is None:
                    break
                latest_put(self.frames,frame)
                seq += 1
        except Exception as exc:
            self.error = f"capture: {exc}"
        finally:
            self.capture_done.set()
            self.source.close()

    def _infer(self):
        try:
            while not self.stop_event.is_set():
                try:
                    frame = self.frames.get(timeout=.1)
                except queue.Empty:
                    if self.capture_done.is_set():
                        break
                    continue
                started = time.monotonic_ns()
                obs = self.estimator.infer(frame)
                completed = time.monotonic_ns()
                obs.inference_started_monotonic_ns = started
                obs.inference_completed_monotonic_ns = completed
                obs.inference_latency_ms = (completed-started)/1e6
                latest_put(self.results,(obs,frame))
        except Exception as exc:
            self.error = f"inference: {exc}"
        finally:
            self.estimator.close()
            self.done.set()

    def start(self):
        self.capture_thread.start()
        self.inference_thread.start()

    def close(self):
        self.stop_event.set()
        # Native camera/inference calls can hang. The daemon threads cannot keep
        # this visualization process alive; no consumer may ignore its expiry.
        self.capture_thread.join(timeout=1)
        self.inference_thread.join(timeout=1)
