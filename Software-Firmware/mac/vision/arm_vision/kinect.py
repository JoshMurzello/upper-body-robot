"""Kinect v1 camera streams through the Homebrew/system libfreenect C API."""
from __future__ import annotations

import ctypes as ct
from ctypes.util import find_library
from dataclasses import dataclass
import time

from .capture import Frame


class FrameMode(ct.Structure):
    _fields_ = [
        ("reserved", ct.c_uint32), ("resolution", ct.c_int),
        ("format", ct.c_int), ("bytes", ct.c_int32),
        ("width", ct.c_int16), ("height", ct.c_int16),
        ("data_bits", ct.c_int8), ("padding_bits", ct.c_int8),
        ("fps", ct.c_int8), ("valid", ct.c_int8),
    ]


class Timeval(ct.Structure):
    _fields_ = [("seconds", ct.c_long), ("microseconds", ct.c_long)]


@dataclass
class KinectFrame(Frame):
    depth_mm: object = None
    depth_captured_ns: int = 0
    video_device_ticks: int = 0
    depth_device_ticks: int = 0
    video_frames: int = 0
    depth_frames: int = 0


class KinectSource:
    """Owns only the camera interface. Native buffers are copied in callbacks."""

    def __init__(self, index=0):
        import numpy as np
        self.np = np
        library = find_library("freenect") or "/opt/homebrew/lib/libfreenect.dylib"
        self.lib = ct.CDLL(library)
        self.ctx, self.device = ct.c_void_p(), ct.c_void_p()
        self.video_started = self.depth_started = False
        self.rgb = self.depth = None
        self.rgb_ns = self.depth_ns = 0
        self.rgb_ticks = self.depth_ticks = 0
        self.video_frames = self.depth_frames = 0
        self.delivered = 0
        self.closed = False
        self._declare_api()
        callback_type = ct.CFUNCTYPE(None, ct.c_void_p, ct.c_void_p, ct.c_uint32)
        self.video_callback = callback_type(self._on_video)
        self.depth_callback = callback_type(self._on_depth)
        self.lib.freenect_set_video_callback.argtypes = [ct.c_void_p, callback_type]
        self.lib.freenect_set_depth_callback.argtypes = [ct.c_void_p, callback_type]
        try:
            self._check(self.lib.freenect_init(ct.byref(self.ctx), None), "initialize USB")
            self.lib.freenect_select_subdevices(self.ctx, 2)  # FREENECT_DEVICE_CAMERA
            self.lib.freenect_set_log_level(self.ctx, 2)  # warnings and errors
            self._check(self.lib.freenect_open_device(self.ctx, ct.byref(self.device), index), "open Kinect")
            video_mode = self.lib.freenect_find_video_mode(1, 5)  # YUV_RGB, 15 fps
            depth_mode = self.lib.freenect_find_depth_mode(1, 4)  # REGISTERED, mm in RGB pixel grid
            if not video_mode.valid or not depth_mode.valid:
                raise RuntimeError("Kinect camera mode is unavailable")
            self._check(self.lib.freenect_set_video_mode(self.device, video_mode), "set color mode")
            self._check(self.lib.freenect_set_depth_mode(self.device, depth_mode), "set depth mode")
            self.lib.freenect_set_video_callback(self.device, self.video_callback)
            self.lib.freenect_set_depth_callback(self.device, self.depth_callback)
            self._check(self.lib.freenect_start_depth(self.device), "start depth")
            self.depth_started = True
            self._check(self.lib.freenect_start_video(self.device), "start color")
            self.video_started = True
        except Exception:
            self.close()
            raise

    def _declare_api(self):
        lib = self.lib
        lib.freenect_init.argtypes = [ct.POINTER(ct.c_void_p), ct.c_void_p]
        lib.freenect_select_subdevices.argtypes = [ct.c_void_p, ct.c_int]
        lib.freenect_set_log_level.argtypes = [ct.c_void_p, ct.c_int]
        lib.freenect_open_device.argtypes = [ct.c_void_p, ct.POINTER(ct.c_void_p), ct.c_int]
        for name in ("video", "depth"):
            find_mode = getattr(lib, f"freenect_find_{name}_mode")
            find_mode.argtypes = [ct.c_int, ct.c_int]
            find_mode.restype = FrameMode
            getattr(lib, f"freenect_set_{name}_mode").argtypes = [ct.c_void_p, FrameMode]
            getattr(lib, f"freenect_start_{name}").argtypes = [ct.c_void_p]
            getattr(lib, f"freenect_stop_{name}").argtypes = [ct.c_void_p]
        lib.freenect_process_events_timeout.argtypes = [ct.c_void_p, ct.POINTER(Timeval)]
        lib.freenect_close_device.argtypes = [ct.c_void_p]
        lib.freenect_shutdown.argtypes = [ct.c_void_p]

    @staticmethod
    def _check(result, action):
        if result < 0:
            raise RuntimeError(f"Cannot {action}: libfreenect error {result}")

    def _on_video(self, device, data, timestamp):
        self.rgb_ns = time.monotonic_ns()
        pointer = ct.cast(data, ct.POINTER(ct.c_uint8))
        self.rgb = self.np.ctypeslib.as_array(pointer, shape=(480*640*3,)).reshape(480, 640, 3).copy()
        self.rgb_ticks = int(timestamp)
        self.video_frames += 1

    def _on_depth(self, device, data, timestamp):
        self.depth_ns = time.monotonic_ns()
        pointer = ct.cast(data, ct.POINTER(ct.c_uint16))
        self.depth = self.np.ctypeslib.as_array(pointer, shape=(480*640,)).reshape(480, 640).copy()
        self.depth_ticks = int(timestamp)
        self.depth_frames += 1

    def read(self, seq):
        deadline = time.monotonic() + 10
        while self.video_frames == self.delivered:
            self._check(self.lib.freenect_process_events_timeout(self.ctx, ct.byref(Timeval(0, 100000))), "read camera events")
            if time.monotonic() > deadline:
                raise RuntimeError("No Kinect color frames in 10 seconds; check power and USB connection")
        self.delivered = self.video_frames
        return KinectFrame(
            self.rgb, self.rgb_ns, seq, "host_callback_receipt", "kinect_v1",
            self.depth, self.depth_ns, self.rgb_ticks, self.depth_ticks,
            self.video_frames, self.depth_frames,
        )

    def close(self):
        if self.closed:
            return
        self.closed = True
        if self.device.value:
            if self.video_started:
                self.lib.freenect_stop_video(self.device)
            if self.depth_started:
                self.lib.freenect_stop_depth(self.device)
            self.lib.freenect_close_device(self.device)
        if self.ctx.value:
            self.lib.freenect_shutdown(self.ctx)
