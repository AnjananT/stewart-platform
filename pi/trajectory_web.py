"""Preview and tune center balancing and trajectory tracking on a loopback web dashboard."""

import argparse
from collections import deque
from concurrent.futures import Future, ThreadPoolExecutor
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
from queue import Empty, Full, Queue
import signal
from threading import Event, Lock, Thread
import time

import cv2
import numpy as np

from balance import (DEFAULT_GAINS, PULSE_AXES, TRAJECTORY_HOLD_S,
                     TRAJECTORY_START_S, BalanceController, BalanceStopped, BallReadiness,
                     load_mix, make_tag_detector, read_sample, recovery_radii, square_corners,
                     smooth_progress, square_reference, tag_corners)
from camera_source import CameraSource, set_exposure
from run_capture import RunCapture
from stewart_link import StewartLink

ROOT = Path(__file__).resolve().parents[1]
WEB = Path(__file__).with_name("trajectory_ui")
LOSSES = (OSError, RuntimeError, ValueError, KeyError, TypeError, IndexError, cv2.error)
START_FPS = 24.0
LEASE_S = 2.0
SETTINGS = {
    "side_mm": (100.0, 10, 200),
    "period_s": (16.0, 6, 120),
    "waypoint_mm": (65.0, 25, 100),
    "segment_s": (4.0, 2, 20),
    "kp": (DEFAULT_GAINS[0], 0, 20),
    "ki": (DEFAULT_GAINS[1], 0, 5),
    "kd": (DEFAULT_GAINS[2], 0, 10),
    "deadband_mm": (0.0, 0, 35),
    "cutoff_hz": (4.0, 0.5, 15),
    "pulse_us": (35, 1, 75),
}
MODE_SETTINGS = {
    "balance": set(),
    "square": {"side_mm", "period_s"},
    "triangle": {"waypoint_mm", "segment_s"},
}
PATH_SETTINGS = set.union(*MODE_SETTINGS.values())
MODES = tuple(MODE_SETTINGS)
TRIANGLE_LABELS = ("A", "B", "C", "Center")
TRIANGLE_SCHEMES = ("jump", "constant", "smooth_ff")
TRIANGLE_ARRIVAL_M = 0.015
TRIANGLE_DWELL_S = 0.30
TRIANGLE_SETTLE_TIMEOUT_S = 8.0
CENTER = (0.0, 0.0)


def segment_reference(start, end, elapsed, duration, *, constant_speed=False):
    fraction = min(1.0, max(0.0, elapsed / duration))
    if constant_speed:
        progress, rate, curvature = fraction, 1.0, 0.0
    else:
        progress, rate = smooth_progress(fraction)
        curvature = 6.0 * (1.0 - 2.0 * fraction)
    delta = tuple(b - a for a, b in zip(start, end))
    return (tuple(a + progress * d for a, d in zip(start, delta)),
            tuple(rate * d / duration for d in delta),
            tuple(curvature * d / duration**2 for d in delta))


def servo_directions(matrix):
    # Resolve each leg's lowering direction relative to the other two. The inverse
    # maps zero-sum A/B/C pulse offsets into the calibrated two-axis pulse basis.
    downhill = (matrix @ np.linalg.pinv(PULSE_AXES)).T
    return downhill / np.linalg.norm(downhill, axis=1, keepdims=True)


class SquareRun:
    """Keep the current phase when the operator changes the period."""

    def __init__(self, start, ball, side_mm, period_s):
        self.initial_time = start
        self.initial_point = ball
        self.center_entry_s = math.hypot(*ball) / 0.035
        self.start = self.previous = start + self.center_entry_s
        self.side_m = side_mm / 1000
        self.rate = 1 / period_s
        self.phase = 0.0

    def reference(self, now, period_s):
        elapsed = now - self.start
        if elapsed < 0:
            return segment_reference(self.initial_point, CENTER, now - self.initial_time, self.center_entry_s)[:2]
        if elapsed < TRAJECTORY_START_S:
            self.previous = now
            return square_reference(elapsed, self.side_m, period_s)

        dt = now - max(self.previous, self.start + TRAJECTORY_START_S)
        self.previous = now
        desired = 1 / period_s
        # Integrate a half-second exponential rate change to avoid a jump in velocity.
        blend = -math.expm1(-dt / 0.5)
        self.phase = (self.phase + desired * dt + (self.rate - desired) * 0.5 * blend) % 1
        self.rate += (desired - self.rate) * blend
        return square_reference(TRAJECTORY_START_S + self.phase / self.rate,
                                self.side_m, 1 / self.rate)


class TriangleRun:
    """Move between waypoints once, pausing until the ball reaches each one."""

    def __init__(self, start, ball, waypoints, segment_s, scheme):
        self.points = (*waypoints, CENTER)
        self.scheme = scheme
        self.index = 0
        self.start = start
        self.source = ball
        self.duration = segment_s
        self.arrived_since = None

    def reference(self, now, ball, next_segment_s):
        if self.index == len(self.points):
            return CENTER, CENTER, CENTER, "Holding center"

        end = self.points[self.index]
        elapsed = now - self.start
        label = TRIANGLE_LABELS[self.index]
        if elapsed < self.duration:
            if self.scheme == "jump":
                return end, CENTER, CENTER, f"Moving to {label}"
            target, velocity, acceleration = segment_reference(
                self.source, end, elapsed, self.duration, constant_speed=self.scheme == "constant"
            )
            return target, velocity, acceleration, f"Moving to {label}"

        if ball is None or math.dist(ball, end) > TRIANGLE_ARRIVAL_M:
            self.arrived_since = None
        elif self.arrived_since is None:
            self.arrived_since = now
        elif now - self.arrived_since >= TRIANGLE_DWELL_S:
            self.index += 1
            self.source, self.start = end, now
            self.duration, self.arrived_since = next_segment_s, None
            return self.reference(now, ball, next_segment_s)

        if elapsed >= self.duration + TRIANGLE_SETTLE_TIMEOUT_S:
            raise BalanceStopped(f"ball did not settle at waypoint {label}")
        return end, CENTER, CENTER, f"Settling at {label}"


def encode(frame):
    success, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 82])
    return jpeg.tobytes() if success else None


class Tracker:
    """Own the camera, serial link, and PID on one thread."""

    def __init__(self, args):
        self.args = args
        self.mode = args.mode
        self.profiles = {
            mode: {name: spec[0] for name, spec in SETTINGS.items()
                   if name in MODE_SETTINGS[mode] or name not in PATH_SETTINGS}
            for mode in MODES
        }
        self.profiles["triangle"].update(deadband_mm=10.0, scheme="smooth_ff")
        self.commands = Queue(maxsize=8)
        self.stop_requested = Event()
        self.last_stop_request = 0.0
        self.shutdown = Event()
        self.preview = None
        self.lease_lock = Lock()
        self.owner = None
        self.deadline = 0
        self.armed = False
        self.camera = self.link = self.matrix = self.directions = self.controller = None
        self.run_started = self.square = self.triangle = None
        self.capture = None
        self.capture_armed = False
        self.capture_note = ""
        self.camera_error = "Opening the camera…"
        self.board_message = "Connect the Arduino to compare firmware levels with the saved tilt calibration."
        self.message = ""
        self.generation = 0
        self.start_radius = 0.0
        self.trail = deque(maxlen=60)
        self.detector = make_tag_detector()
        self.clear_camera_state()
        self.publish()
        self.worker = Thread(target=self.work, name="trajectory-control")
        self.worker.start()

    def clear_camera_state(self):
        self.fps = 0.0
        self.tags_visible = None
        self.geometry_ok = False
        self.ball = None
        self.last_frame = self.tag_checked = self.fps_since = time.perf_counter()
        self.frame_count = 0
        self.reset_readiness()

    def reset_readiness(self):
        self.readiness = BallReadiness(self.start_radius)
        self.ball_ready = False

    def preflight_ready(self):
        return (self.geometry_ok and self.camera_error is None and self.fps >= START_FPS
                and self.matrix is not None and time.perf_counter() - self.last_frame <= 0.16)

    def publish(self):
        running = self.run_started is not None
        preflight = self.preflight_ready()
        self.status = {
            "running": running,
            "armed": self.armed,
            "mode": self.mode,
            "camera": self.camera_error,
            "camera_generation": self.generation,
            "geometry_ok": self.geometry_ok,
            "board_ready": self.matrix is not None,
            "board_message": self.board_message,
            "message": self.message,
            "tags_visible": self.tags_visible,
            "fps": self.fps,
            "ball_mm": self.ball,
            "ball_ready": self.ball_ready,
            "ready": preflight and self.ball_ready,
            "can_start": not self.armed and preflight,
            "start_radius_mm": self.start_radius * 1000,
            "max_side_mm": self.max_side() if self.camera is not None else SETTINGS["side_mm"][2],
            "max_waypoint_mm": self.max_waypoint() if self.camera is not None else SETTINGS["waypoint_mm"][2],
            "settings": self.settings.copy(),
            "detection": self.detection() if self.camera is not None else None,
            "capture_note": self.capture_note,
            "telemetry": self.telemetry if running else None,
        }

    def detection(self):
        cfg = self.camera.cfg
        return {key: cfg.get(key) for key in ("exposure", "lower_hsv", "upper_hsv")}

    @property
    def settings(self):
        return self.profiles[self.mode]

    def max_side(self):
        return min(SETTINGS["side_mm"][2], math.ceil(self.start_radius * math.sqrt(2) * 1000) - 1)

    def max_waypoint(self):
        return min(SETTINGS["waypoint_mm"][2], math.floor(self.start_radius * 1000))

    def triangle_waypoints(self):
        radius = min(self.settings["waypoint_mm"], self.max_waypoint()) / 1000
        return tuple(tuple(point) for point in (self.directions * radius).tolist())

    def open_camera(self):
        camera = CameraSource(self.args.config)
        try:
            self.start_radius, _ = recovery_radii(camera)
            if camera.cfg.get("exposure") is None:
                value = camera.cap.get(cv2.CAP_PROP_EXPOSURE)
                if math.isfinite(value):
                    camera.cfg["exposure"] = round(value)
        except Exception:
            camera.close()
            raise
        self.camera = camera
        self.clear_camera_state()
        self.generation += 1

    def connect_board(self):
        if self.armed:
            raise ValueError("Stop and level the plate before reconnecting the Arduino.")
        if not self.geometry_ok or self.camera_error is not None:
            raise ValueError("A live camera matching the saved calibration is required before connecting.")
        self.close_board()
        try:
            self.link = StewartLink(self.args.port, timeout=0.06)
            self.matrix = load_mix(self.args.mix, self.camera.cfg, self.link.levels)
            self.directions = servo_directions(self.matrix)
            _, stop_radius = recovery_radii(self.camera)
            BalanceController(self.link, self.matrix, DEFAULT_GAINS, self.settings["pulse_us"], stop_radius_m=stop_radius)
        except LOSSES as exc:
            self.close_board()
            self.board_message = f"Arduino check failed. {exc}"
            raise ValueError(self.board_message) from exc
        self.board_message = f"Saved tilt calibration matches. Level pulses {', '.join(map(str, self.link.levels))} µs."

    def close_board(self):
        if self.link is not None:
            self.link.ser.close()
        self.link = self.matrix = self.directions = None

    def select_mode(self, proposed):
        mode = proposed.get("mode")
        if mode not in MODES:
            raise ValueError("Choose Balance, Square, or Triangle.")
        if self.armed:
            raise ValueError("Stop and level the plate before changing modes.")
        if self.mode != mode:
            self.mode = mode
            self.reset_readiness()
            self.message = ""

    def apply_settings(self, proposed):
        if not isinstance(proposed, dict):
            raise ValueError("Expected a settings object.")
        if proposed.get("mode", self.mode) != self.mode:
            raise ValueError("The mode changed. Apply settings again in the current mode.")
        changes = {name: value for name, value in proposed.items() if name != "mode"}
        if changes.keys() - self.settings.keys():
            raise ValueError("Unknown setting for this mode.")
        result = self.settings | changes
        path_limits = {"side_mm": self.max_side(), "waypoint_mm": self.max_waypoint()} if self.camera else {}
        for name, value in result.items():
            if name == "scheme":
                if value not in TRIANGLE_SCHEMES:
                    raise ValueError("Choose a listed triangle scheme.")
                if self.armed and value != self.settings["scheme"]:
                    raise ValueError("Stop tracking before changing the scheme.")
                continue
            _, low, high = SETTINGS[name]
            high = path_limits.get(name, high)
            if type(value) not in (int, float) or not low <= value <= high:
                raise ValueError(f"{name} must be between {low:g} and {high:g}.")
        if self.square is not None and result["side_mm"] != self.settings["side_mm"]:
            raise ValueError("Stop tracking before changing the square side.")
        if self.triangle is not None and result["waypoint_mm"] != self.settings["waypoint_mm"]:
            raise ValueError("Stop tracking before changing the waypoint radius.")
        if self.controller is not None:
            self.configure_controller(result)
        if self.capture is not None and result != self.settings:
            self.capture.change(time.perf_counter(), "settings", result)
        self.profiles[self.mode] = result

    def configure_controller(self, settings):
        self.controller.set_gains(tuple(settings[key] for key in ("kp", "ki", "kd")))
        self.controller.set_pulse_limit(settings["pulse_us"])
        self.controller.position_deadband_m = settings["deadband_mm"] / 1000
        for pid in self.controller.controllers:
            pid.d_cutoff_hz = settings["cutoff_hz"]

    def apply_detection(self, proposed):
        if self.camera is None:
            raise ValueError("Wait for the camera before tuning detection.")
        if not isinstance(proposed, dict) or set(proposed) != {"exposure", "lower_hsv", "upper_hsv"}:
            raise ValueError("Exposure and both HSV bounds are required.")
        exposure = proposed["exposure"]
        low, high = proposed["lower_hsv"], proposed["upper_hsv"]
        if type(exposure) is not int or not -100 <= exposure <= 10000:
            raise ValueError("Exposure must be an integer in camera units.")
        if not all(isinstance(bound, list) and len(bound) == 3 for bound in (low, high)) or not all(
            type(lo) is int and type(hi) is int and 0 <= lo <= hi <= limit
            for lo, hi, limit in zip(low, high, (179, 255, 255))
        ):
            raise ValueError("Set ordered HSV bounds. H is 0–179, S and V are 0–255.")
        previous = self.detection()
        if proposed == previous:
            return
        if exposure != previous["exposure"]:
            if not set_exposure(self.camera.cap, exposure):
                raise ValueError("The camera rejected that exposure.")
            actual = self.camera.cap.get(cv2.CAP_PROP_EXPOSURE)
            if math.isfinite(actual):
                proposed = proposed | {"exposure": round(actual)}
        self.camera.cfg.update(proposed)
        if self.capture is not None:
            self.capture.change(time.perf_counter(), "detection", proposed)
        self.reset_readiness()
        self.fps_since = time.perf_counter()
        self.frame_count = 0
        if self.run_started is None:
            self.fps = 0.0

    def start(self, payload, submitted):
        if self.armed:
            raise ValueError("The dashboard is already armed.")
        if payload.get("mode", "square") != self.mode:
            raise ValueError("The mode changed. Review the settings and start again.")
        if submitted <= self.last_stop_request or self.shutdown.is_set():
            raise ValueError("Start was canceled.")
        if payload.get("rim_confirmed") is not True:
            raise ValueError("Confirm that the overlay lines up with the full physical rim.")
        if not self.preflight_ready():
            raise ValueError("Check the camera and Arduino before starting.")
        owner = payload.get("owner")
        if not isinstance(owner, str) or not 16 <= len(owner) <= 80:
            raise ValueError("Open the dashboard to start a run.")
        record = payload.get("record", False)
        if type(record) is not bool:
            raise ValueError("Record run must be checked or unchecked.")
        self.apply_settings({})
        self.armed = True
        self.message = ""
        self.capture_armed = record
        self.capture_note = "Waiting to record a run." if record else ""
        with self.lease_lock:
            self.owner, self.deadline = owner, time.perf_counter() + LEASE_S
        if not self.link.level():
            raise RuntimeError("Arduino did not acknowledge the level command.")

    def start_run(self, ball):
        _, stop_radius = recovery_radii(self.camera)
        self.link.drain()
        self.link.timeouts = 0
        # Mark the run before arming so any failed serial operation takes the level path.
        self.run_started = time.perf_counter()
        if self.mode == "square":
            self.square = SquareRun(self.run_started, ball, self.settings["side_mm"], self.settings["period_s"])
        elif self.mode == "triangle":
            self.triangle = TriangleRun(self.run_started, ball, self.triangle_waypoints(),
                                        self.settings["segment_s"], self.settings["scheme"])
        self.error_sq = self.error_count = 0
        self.telemetry = None
        self.ball_ready = False
        self.trail.clear()
        self.message = ""
        self.controller = BalanceController(
            self.link, self.matrix, DEFAULT_GAINS, self.settings["pulse_us"], stop_radius_m=stop_radius
        )
        self.configure_controller(self.settings)
        if not self.link.link():
            raise RuntimeError("Arduino did not enter link mode.")
        if self.stop_requested.is_set() or self.shutdown.is_set():
            self.stop("Stopped.")
            return
        self.link.send_us(*self.link.levels)
        if self.capture_armed:
            path = ()
            if self.triangle is not None:
                path = self.triangle.points
            elif self.square is not None:
                corners = square_corners(self.square.side_m)
                path = (*corners, corners[0])
            self.capture = RunCapture(self.mode, self.run_started, ball, path, self.settings,
                                      self.camera.cfg, self.matrix, self.link.levels)
            self.capture_note = "Recording control samples…"

    def heartbeat(self, owner):
        with self.lease_lock:
            if self.owner == owner and self.owner is not None and time.perf_counter() < self.deadline:
                self.deadline = time.perf_counter() + LEASE_S

    def request_stop(self):
        self.last_stop_request = time.perf_counter()
        self.stop_requested.set()

    def stop(self, reason, *, wait_for_ball=False):
        if not self.armed:
            return
        self.armed = wait_for_ball
        self.run_started = self.controller = self.square = self.triangle = None
        self.trail.clear()
        self.reset_readiness()
        self.message = reason
        try:
            if not self.link.level():
                raise RuntimeError("Arduino did not acknowledge the level command.")
        except (RuntimeError, OSError) as exc:
            self.armed = False
            self.message += f" {exc}"
            self.board_message = "Reconnect the Arduino before the next run."
            self.close_board()
        if not self.armed:
            self.capture_armed = False
            with self.lease_lock:
                self.owner = None
        if self.capture is not None:
            try:
                directory = self.capture.save(ROOT / "logs/experiments", self.message)
                self.capture_note = f"Saved {directory.relative_to(ROOT)}"
            except (OSError, ValueError) as exc:
                self.capture_note = f"Could not save run data. {exc}"
            finally:
                self.capture = None
        elif not self.capture_armed and self.capture_note == "Waiting to record a run.":
            self.capture_note = "Stopped before a run started."
        self.publish()

    def process_commands(self):
        if self.stop_requested.is_set():
            self.stop("Stopped from the dashboard. The plate was commanded to level.")
            self.stop_requested.clear()
        # Process one command per frame, keeping camera and control work ahead of UI bursts.
        try:
            action, payload, result, submitted = self.commands.get_nowait()
        except Empty:
            return
        if not result.set_running_or_notify_cancel():
            return
        was_armed = self.armed
        try:
            if action == "connect":
                self.connect_board()
            elif action == "start":
                self.start(payload, submitted)
            elif action == "settings":
                self.apply_settings(payload)
            elif action == "mode":
                self.select_mode(payload)
            elif action == "detection":
                self.apply_detection(payload)
        except LOSSES as exc:
            if action == "start" and not was_armed and self.armed:
                self.stop(f"Start failed. {exc}")
            self.publish()
            result.set_exception(exc)
        else:
            self.publish()
            result.set_result(self.status)

    def update_run(self, sample, now):
        if not self.armed:
            return CENTER
        with self.lease_lock:
            expired = now >= self.deadline
        if expired or self.stop_requested.is_set() or self.shutdown.is_set():
            self.stop("Browser connection ended. The plate was commanded to level." if expired else "Stopped.")
        elif self.run_started is not None:
            return self.control(sample, now)
        elif self.ball_ready and self.preflight_ready():
            self.start_run(sample[1:3])
            if self.run_started is not None and self.mode != "balance":
                return sample[1:3]
        return CENTER

    def control(self, sample, now):
        ball = sample[1:3] if sample is not None and sample[0] else None
        count_error = True
        acceleration_ff = CENTER
        if self.square is not None:
            elapsed = now - self.square.start
            target, velocity = self.square.reference(now, self.settings["period_s"])
            count_error = elapsed >= TRAJECTORY_START_S
            if elapsed < 0:
                phase = "Moving to center"
            elif elapsed < TRAJECTORY_HOLD_S:
                phase = "Center hold"
            else:
                phase = "Following square" if count_error else "Entering square"
        elif self.triangle is not None:
            target, velocity, acceleration_ff, phase = self.triangle.reference(
                now, ball, self.settings["segment_s"]
            )
        else:
            target, velocity = CENTER, (None, None)
            phase = "Balancing"
        feedback_velocity = velocity
        if self.triangle is not None:
            if self.triangle.scheme == "jump":
                feedback_velocity = (None, None)
            elif self.triangle.scheme == "constant":
                feedback_velocity = CENTER
        try:
            pulses = self.controller.step(sample, target, target_velocity=feedback_velocity,
                                          acceleration_ff=acceleration_ff)
        except BalanceStopped:
            if self.capture is not None:
                self.capture.add(now, phase, sample, target, velocity, (None, None, None), None)
            raise
        self.link.send_us(*pulses)
        if self.capture is not None:
            self.capture.add(now, phase, sample, target, velocity, pulses, self.controller.saturated)
        error = None
        if ball is not None:
            self.trail.append(ball)
            error = math.dist(target, ball) * 1000
            if count_error:
                self.error_sq += error**2
                self.error_count += 1
        else:
            self.trail.clear()
        self.telemetry = {
            "phase": phase,
            "error_mm": error,
            "rms_mm": math.sqrt(self.error_sq / self.error_count) if self.error_count else None,
            "saturated": self.controller.saturated,
            "offsets_us": [int(pulse - level) for pulse, level in zip(pulses, self.link.levels)],
        }
        return target

    def update_camera(self, sample, now):
        if sample is None:
            self.ball = None
            self.ball_ready = self.readiness.ready(None)
            if now - self.last_frame > 0.4:
                raise RuntimeError("Camera stopped delivering frames.")
            return
        self.camera_error = None
        self.last_frame = now
        self.frame_count += 1
        if now - self.fps_since >= 1.0:
            self.fps = self.frame_count / (now - self.fps_since)
            self.fps_since, self.frame_count = now, 0
            if self.run_started is not None and self.fps < 20:
                self.stop("Camera dropped below 20 fps. The plate was commanded to level.")
        camera = self.camera
        height, width = camera.frame.shape[:2]
        cx, cy = camera.center_px
        radius = camera.plate[1]
        self.geometry_ok = ((height, width) == (camera.cfg["height"], camera.cfg["width"])
                            and radius + 2 <= min(cx, cy, width - 1 - cx, height - 1 - cy))
        if self.armed and not self.geometry_ok:
            self.stop("Camera geometry changed. The plate was commanded to level.")
        self.ball = [v * 1000 for v in sample[1:3]] if sample[0] else None
        self.ball_ready = self.readiness.ready(sample) if self.run_started is None else False
        if self.run_started is None and now - self.tag_checked >= 0.75:
            self.tags_visible = tag_corners(self.detector, self.camera.frame) is not None
            self.tag_checked = now

    def work(self):
        next_open = next_preview = 0.0
        pending = None
        try:
            with ThreadPoolExecutor(max_workers=1) as encoder:
                while not self.shutdown.is_set():
                    now = time.perf_counter()
                    if self.camera is None and now >= next_open:
                        try:
                            self.open_camera()
                        except LOSSES as exc:
                            self.camera_error = str(exc)
                            next_open = now + 2
                    self.process_commands()
                    if self.camera is None:
                        self.publish()
                        self.shutdown.wait(0.05)
                        continue
                    try:
                        if self.armed:
                            sample = read_sample(self.camera, self.link)
                        else:
                            sample = self.camera.read()
                        now = time.perf_counter()
                        self.update_camera(sample, now)
                        target = self.update_run(sample, now)
                        if pending is not None and pending.done():
                            jpeg = pending.result()
                            if jpeg is not None:
                                self.preview = (f'"{time.monotonic_ns():x}"', jpeg)
                            pending = None
                        if sample is not None and pending is None and now >= next_preview:
                            path, labels = (), ()
                            if self.mode == "square":
                                path = square_corners(self.settings["side_mm"] / 1000)
                            elif self.mode == "triangle" and self.directions is not None:
                                path, labels = (*self.triangle_waypoints(), CENTER), TRIANGLE_LABELS
                            frame = self.camera.view(
                                target,
                                start_radius_m=self.start_radius if self.run_started is None else None,
                                path_m=path,
                                close_path=self.mode == "square",
                                path_labels=labels,
                                trail_m=self.trail,
                            )
                            pending = encoder.submit(encode, frame)
                            next_preview = now + 1 / 15
                        if sample is None:
                            self.shutdown.wait(0.01)
                    except BalanceStopped as exc:
                        self.stop(f"{str(exc).capitalize()}. The plate was commanded to level.",
                                  wait_for_ball=self.mode == "balance")
                    except LOSSES as exc:
                        self.stop(f"Tracking stopped. {exc}")
                        self.close_board()
                        self.board_message = "Check the Arduino again after the camera recovers."
                        self.camera.close()
                        self.camera = None
                        self.camera_error = str(exc)
                        self.clear_camera_state()
                        self.preview = None
                        pending = None
                        next_open = now + 2
                    self.publish()
        finally:
            self.stop("Tracking server shut down.")
            self.close_board()
            if self.camera is not None:
                self.camera.close()

    def close(self):
        self.shutdown.set()
        self.worker.join()


class Dashboard(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    @property
    def tracker(self):
        return self.server.tracker

    def send(self, status, content_type, body, *, etag=None):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        if status not in (HTTPStatus.NO_CONTENT, HTTPStatus.NOT_MODIFIED):
            self.send_header("Content-Length", str(len(body)))
        if etag is not None:
            self.send_header("ETag", etag)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if body:
            self.wfile.write(body)

    def json(self, status, body):
        self.send(status, "application/json", json.dumps(body, allow_nan=False).encode())

    def valid_host(self):
        return self.headers.get("Host") == f"127.0.0.1:{self.server.server_port}"

    def do_GET(self):
        if not self.valid_host():
            self.send_error(HTTPStatus.FORBIDDEN)
            return
        files = {"/": ("index.html", "text/html"), "/app.js": ("app.js", "text/javascript"),
                 "/style.css": ("style.css", "text/css")}
        if self.path in files:
            path, content_type = files[self.path]
            self.send(HTTPStatus.OK, f"{content_type}; charset=utf-8", (WEB / path).read_bytes())
        elif self.path == "/api/status":
            self.json(HTTPStatus.OK, self.tracker.status)
        elif self.path == "/api/frame":
            self.preview_frame()
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def preview_frame(self):
        preview = self.tracker.preview
        if preview is None:
            self.send(HTTPStatus.NO_CONTENT, "image/jpeg", b"")
            return
        etag, jpeg = preview
        unchanged = self.headers.get("If-None-Match") == etag
        try:
            self.send(HTTPStatus.NOT_MODIFIED if unchanged else HTTPStatus.OK,
                      "image/jpeg", b"" if unchanged else jpeg, etag=etag)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_POST(self):
        origin = f"http://127.0.0.1:{self.server.server_port}"
        if not self.valid_host() or self.headers.get("Origin", origin) != origin:
            self.send_error(HTTPStatus.FORBIDDEN)
            return
        action = self.path.removeprefix("/api/")
        if self.path != f"/api/{action}" or action not in (
            "connect", "start", "settings", "mode", "detection", "heartbeat", "stop"
        ):
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if self.headers.get_content_type() != "application/json" or not 0 < length <= 4096:
                raise ValueError("Expected a JSON object.")
            payload = json.loads(self.rfile.read(length))
            if not isinstance(payload, dict):
                raise ValueError("Expected a JSON object.")
            if action == "heartbeat":
                self.tracker.heartbeat(payload.get("owner"))
                result = {}
            elif action == "stop":
                self.tracker.request_stop()
                result = {}
            else:
                response = Future()
                self.tracker.commands.put_nowait((action, payload, response, time.perf_counter()))
                try:
                    result = response.result(timeout=10)
                except TimeoutError:
                    if action == "start":
                        self.tracker.request_stop()
                    response.cancel()
                    raise ValueError("The control loop did not respond in time.") from None
        except Full:
            self.json(HTTPStatus.SERVICE_UNAVAILABLE, {"error": "The control loop is busy."})
        except LOSSES as exc:
            self.json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
        else:
            self.json(HTTPStatus.OK, result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=MODES, default="square", help="initial dashboard mode")
    parser.add_argument("--port", default="/dev/ttyACM0", help="Arduino serial port")
    parser.add_argument("--config", type=Path, default=ROOT / "logs/camera-c270.json",
                        help="camera calibration (default logs/camera-c270.json)")
    parser.add_argument("--mix", type=Path, default=ROOT / "logs/balance-c270-mix.json",
                        help="saved tilt calibration (default logs/balance-c270-mix.json)")
    parser.add_argument("--http-port", type=int, default=8765, help="loopback web port (default 8765)")
    args = parser.parse_args()

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    with ThreadingHTTPServer(("127.0.0.1", args.http_port), Dashboard) as server:
        server.tracker = Tracker(args)
        print(f"Stewart trajectory dashboard at http://127.0.0.1:{server.server_port}/", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.tracker.close()


if __name__ == "__main__":
    main()
