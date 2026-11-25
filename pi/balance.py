"""Balance or track a ball trajectory using the camera and Arduino Mega."""

import argparse
import csv
import json
import math
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
from functools import partial
from pathlib import Path

import cv2
import numpy as np

from camera_source import CONFIG, CameraSource
from pid import PID
from stewart_link import StewartLink

# Two independent, zero-sum pulse changes. The camera measures what each one does.
PULSE_AXES = np.array([[1, 0], [-1, 1], [0, -1]])
TAG_IDS = (27, 33, 45)
PROBE_US = 50
LOST_S = 0.25
DEFAULT_GAINS = (4.0, 0.55, 3.0)
PULSE_LIMIT_US = 50
START_MARGIN_M = 0.010
APPROACH_ERROR_M = 0.035
TRAJECTORY_HOLD_S = 2.0
TRAJECTORY_ENTRY_S = 1.0
TRAJECTORY_START_RADIUS_M = 0.020
TRAJECTORY_START_S = TRAJECTORY_HOLD_S + TRAJECTORY_ENTRY_S


def tag_corners(detector, frame):
    corners, ids, _ = detector.detectMarkers(frame)
    by_id = {} if ids is None else dict(zip(ids.ravel(), corners))
    if any(tag not in by_id for tag in TAG_IDS):
        return None
    return np.concatenate([by_id[tag].reshape(4, 2) for tag in TAG_IDS])


def make_tag_detector():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    parameters = cv2.aruco.DetectorParameters()
    # Fitting tag edges is steadier when individual corners sit in shadow.
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_CONTOUR
    return cv2.aruco.ArucoDetector(dictionary, parameters)


def downhill_acceleration(reference, corners, center, focal_px):
    origin = np.asarray(center, dtype=np.float32)
    source, target = reference - origin, corners - origin
    corner_tolerance_px = 2.0
    transform, _ = cv2.findHomography(source, target, cv2.RANSAC, corner_tolerance_px)
    if transform is None or not np.isfinite(transform).all() or abs(transform[2, 2]) < 1e-8:
        raise RuntimeError("could not measure the plate tilt from the tags")
    projected = cv2.perspectiveTransform(source[None], transform)[0]
    consistent = np.linalg.norm(projected - target, axis=1) <= corner_tolerance_px
    # Keep enough corners to constrain the fit and support it at every tag.
    if consistent.sum() < 10 or np.any(consistent.reshape(len(TAG_IDS), 4).sum(axis=1) < 3):
        raise RuntimeError("tag corners disagree on the plate tilt")
    # Near overhead, the homography denominator is relative depth. Its gradient
    # points downhill. Convert image y down to controller y up. The focal length
    # and hollow-sphere rolling model set an approximate acceleration scale.
    slope = transform[2, :2] / transform[2, 2] * focal_px
    return (3.0 / 5.0) * 9.81 * slope * [1, -1]


def read_sample(cam, link):
    start = time.perf_counter()
    sample = cam.read()
    link.drain()
    if link.timeouts:
        raise RuntimeError("Arduino watchdog timed out")
    if time.perf_counter() - start > 0.16:
        raise RuntimeError("camera or serial read took too long")
    return sample


def measure_tags(cam, link, detector, pulses, hold_s):
    observed = []
    start = time.perf_counter()
    while time.perf_counter() - start < hold_s:
        link.send_us(*pulses)
        sample = read_sample(cam, link)
        if sample is None:
            continue
        if sample[0] and math.hypot(*sample[1:3]) >= 0.1:
            raise RuntimeError("ball is too close to the rim for the tilt measurement")
        if sample[3] - start >= hold_s - 0.24:
            corners = tag_corners(detector, cam.frame)
            if corners is not None:
                observed.append(corners)
    if len(observed) < 4:
        raise RuntimeError("could not see all three AprilTags during the tilt measurement")
    return np.median(observed, axis=0)


def calibrate(cam, link, detector):
    level = np.asarray(link.levels)
    columns = []
    for leg in range(len(level)):
        accelerations = []
        for sign in (-1, 1):
            reference = measure_tags(cam, link, detector, level, 0.68)
            pulses = level.copy()
            pulses[leg] += sign * PROBE_US
            if link.saturated(pulses):
                raise RuntimeError("tilt measurement would hit a firmware travel limit")
            corners = measure_tags(cam, link, detector, pulses, 0.72)
            link.send_us(*level)
            accelerations.append(downhill_acceleration(
                reference, corners, cam.center_px, cam.frame.shape[1] * 0.9))
        columns.append((accelerations[1] - accelerations[0]) / (2 * PROBE_US))
    return check_mix(np.column_stack(columns) @ PULSE_AXES)


def check_mix(matrix):
    if matrix.shape != (2, 2) or not np.isfinite(matrix).all():
        raise RuntimeError("invalid tilt calibration")
    strong, weak = np.linalg.svd(matrix, compute_uv=False)
    if weak < 0.0005 or strong > 0.05 or strong / weak > 5:
        raise RuntimeError(f"weak or inconsistent plate movement measured: {matrix}")
    return matrix


def load_mix(path, camera_config, levels):
    saved = json.loads(path.read_text())
    setup = saved["setup"]
    geometry = ("camera_index", "width", "height", "fourcc", "center_px", "rim_px", "plate_radius_m")
    if setup["levels"] != list(levels) or any(setup["camera"].get(k) != camera_config.get(k) for k in geometry):
        raise RuntimeError("camera or level settings changed; repeat the tilt calibration")
    return check_mix(np.array(saved["acceleration_per_us"]))


def recovery_radii(camera):
    """Ball-center limits for arming and running, based on the calibrated disc."""
    stop_radius = camera.cfg["plate_radius_m"] - camera.ball_radius_m
    start_radius = stop_radius - START_MARGIN_M
    if not math.isfinite(start_radius) or start_radius <= 0:
        raise ValueError("plate needs room for the ball and a rim margin")
    return start_radius, stop_radius


class BallReadiness:
    def __init__(self, start_radius_m=0.06):
        self.anchor = None
        self.start_radius_m = start_radius_m

    def ready(self, sample):
        if sample is None or not sample[0] or math.hypot(*sample[1:3]) > self.start_radius_m:
            self.anchor = None
            return False
        _, x, y, t = sample
        if self.anchor is None or math.hypot(x - self.anchor[0], y - self.anchor[1]) > 0.008:
            self.anchor = (x, y, t)
        return t - self.anchor[2] >= 0.18


def wait_for_ball(cam, link, wait_s, *, near_center=False):
    start_radius, _ = recovery_radii(cam)
    if near_center:
        start_radius = min(start_radius, TRAJECTORY_START_RADIUS_M)
    print(f"Ready. Release the ball within {start_radius * 1000:.0f} mm of center.", flush=True)
    deadline = time.perf_counter() + wait_s
    readiness = BallReadiness(start_radius)
    while time.perf_counter() < deadline:
        link.send_us(*link.levels)
        if readiness.ready(read_sample(cam, link)):
            return
    raise RuntimeError(f"no stable ball in the start area after {wait_s:g} seconds")


class BalanceStopped(RuntimeError):
    pass


class BalanceController:
    def __init__(self, link, acceleration_per_us, gains, max_offset_us, *, stop_radius_m=0.10):
        self.level = np.asarray(link.levels)
        self.mixer = PULSE_AXES @ np.linalg.inv(acceleration_per_us)
        lower, upper = np.asarray(link.limits).T
        self.positive_travel = upper - self.level
        self.negative_travel = self.level - lower
        if np.any(self.positive_travel <= 0) or np.any(self.negative_travel <= 0) or max_offset_us <= 0:
            raise RuntimeError("a servo has no travel on one side of its level position")
        self.set_pulse_limit(max_offset_us)
        self.controllers = [PID(*gains, d_cutoff_hz=4, i_limit=0.15, out_limit=1.0,
                                reset_i_at_target=False) for _ in range(2)]
        self.last_valid = time.perf_counter()
        self.saturated = False
        self.stop_radius_m = stop_radius_m
        self.position_deadband_m = 0.0

    def set_gains(self, gains):
        for pid in self.controllers:
            # i_term already stores the integral's contribution to the output.
            # Keep that correction when changing how quickly it accumulates.
            if gains[1] == 0:
                pid.i_term = 0.0
            pid.kp, pid.ki, pid.kd = gains

    def set_pulse_limit(self, max_offset_us):
        self.positive_room = np.minimum(self.positive_travel, max_offset_us)
        self.negative_room = np.minimum(self.negative_travel, max_offset_us)

    def _scale(self, offsets):
        # Reduce both tilt axes together when a leg reaches its limit.
        return max(1.0, np.max(offsets / self.positive_room), np.max(-offsets / self.negative_room))

    def step(self, sample, target=(0.0, 0.0), *, target_velocity=(None, None), acceleration_ff=(0.0, 0.0)):
        if sample is None or not sample[0]:
            for controller in self.controllers:
                controller.reset()
            self.saturated = False
            if time.perf_counter() - self.last_valid > LOST_S:
                raise BalanceStopped("lost the ball")
            return self.level
        _, x, y, t = sample
        if math.hypot(x, y) >= self.stop_radius_m:
            raise BalanceStopped(f"ball reached the {self.stop_radius_m * 1000:.0f} mm rim guard")
        self.last_valid = t
        error = math.hypot(target[0] - x, target[1] - y)
        # Limit the proportional push on the way in while keeping full velocity damping.
        # Reserve integration for near the target, where it can correct a persistent offset.
        approach_scale = APPROACH_ERROR_M / max(APPROACH_ERROR_M, error)
        # Subtract the radial deadband from the position error so the restoring force
        # grows continuously at its boundary. Keep velocity damping and any learned tilt bias.
        position_scale = max(0.0, error - self.position_deadband_m) / error if error else 0.0
        integrate = approach_scale == 1 and error > self.position_deadband_m
        previous_i = [pid.i_term for pid in self.controllers]
        acceleration = [
            pid.update(setpoint, position, t, proportional_scale=approach_scale * position_scale,
                       integrate=integrate, setpoint_velocity=velocity)
            for pid, setpoint, position, velocity in zip(self.controllers, target, (x, y), target_velocity)
        ]
        offsets = self.mixer @ np.add(acceleration, acceleration_ff)
        scale = self._scale(offsets)
        self.saturated = bool(scale > 1.0)
        if self.saturated and any(pid.i_term != old for pid, old in zip(self.controllers, previous_i)):
            # The leg limits can saturate earlier than the individual PID outputs.
            for pid, old in zip(self.controllers, previous_i):
                p, _, d = pid.terms
                pid.i_term = old
                pid.terms = (p, old, d)
            feedback = np.clip([sum(pid.terms) for pid in self.controllers], -1, 1)
            offsets = self.mixer @ (feedback + acceleration_ff)
            scale = self._scale(offsets)
        return np.rint(self.level + offsets / scale).astype(int)


def smooth_progress(fraction):
    return fraction**2 * (3.0 - 2.0 * fraction), 6.0 * fraction * (1.0 - fraction)


def circle_reference(elapsed_s, radius_m, angular_speed):
    """Hold the center, then enter the circle with continuous position and velocity."""
    moving_s = max(0.0, elapsed_s - TRAJECTORY_HOLD_S)
    progress, rate = smooth_progress(min(1.0, moving_s / TRAJECTORY_ENTRY_S))
    radius = radius_m * progress
    radial_speed = radius_m * rate / TRAJECTORY_ENTRY_S
    phase = angular_speed * moving_s
    cos_phase, sin_phase = math.cos(phase), math.sin(phase)
    return ((radius * cos_phase, radius * sin_phase),
            (radial_speed * cos_phase - radius * angular_speed * sin_phase,
             radial_speed * sin_phase + radius * angular_speed * cos_phase))


def square_corners(side_m):
    half = side_m / 2
    return ((-half, -half), (half, -half), (half, half), (-half, half))


def square_reference(elapsed_s, side_m, period_s):
    """Ease from center to the first corner, then traverse four straight sides."""
    corners = square_corners(side_m)
    if elapsed_s < TRAJECTORY_START_S:
        fraction = max(0.0, elapsed_s - TRAJECTORY_HOLD_S) / TRAJECTORY_ENTRY_S
        start, end = (0.0, 0.0), corners[0]
        seconds = TRAJECTORY_ENTRY_S
    else:
        phase = ((elapsed_s - TRAJECTORY_START_S) % period_s) / period_s * 4
        edge = min(int(phase), 3)
        fraction = phase - edge
        start, end = corners[edge], corners[(edge + 1) % 4]
        seconds = period_s / 4
    progress, rate = smooth_progress(fraction)
    dx, dy = end[0] - start[0], end[1] - start[1]
    return ((start[0] + progress * dx, start[1] + progress * dy),
            (rate * dx / seconds, rate * dy / seconds))


@contextmanager
def trial_video(path, frame_size):
    """Record annotated frames without waiting for the encoder in the control loop."""
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 30.0, frame_size)
    try:
        if not writer.isOpened():
            raise RuntimeError(f"could not open trial video {path}")
        with ThreadPoolExecutor(max_workers=1) as encoder:
            pending = None

            def record(camera, target, elapsed_s):
                nonlocal pending
                if pending is not None:
                    if not pending.done():
                        return
                    pending.result()
                frame = camera.view(target)
                cv2.putText(frame, f"{elapsed_s:5.2f} s", (12, 30), cv2.FONT_HERSHEY_SIMPLEX,
                            0.75, (255, 255, 255), 2)
                pending = encoder.submit(writer.write, frame)

            try:
                yield record
            finally:
                if pending is not None:
                    pending.result()
    finally:
        writer.release()


def balance(cam, link, acceleration_per_us, args, rows, *, reference=None, record=None):
    _, stop_radius = recovery_radii(cam)
    controller = BalanceController(link, acceleration_per_us, (args.kp, args.ki, args.kd),
                                   args.max_offset_us, stop_radius_m=stop_radius)
    start = time.perf_counter()
    while time.perf_counter() - start < args.duration:
        sample = read_sample(cam, link)
        tracked = sample is not None and sample[0]
        elapsed_s = (sample[3] if tracked else time.perf_counter()) - start
        target, velocity = (0.0, 0.0), (None, None)
        if reference is not None:
            target, velocity = reference(elapsed_s)
        if record is not None and sample is not None:
            record(cam, target, elapsed_s)
        try:
            pulses = controller.step(sample, target, target_velocity=velocity)
        except BalanceStopped as exc:
            link.send_us(*link.levels)
            return str(exc)
        link.send_us(*pulses)
        x, y = sample[1:3] if tracked else (None, None)
        row = (elapsed_s, x, y, *pulses)
        if reference is not None:
            row += target
        rows.append(row)
    return "trial completed"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Arduino serial port")
    parser.add_argument("--config", type=Path, default=CONFIG, help="camera calibration")
    parser.add_argument("--mix", type=Path, help="save or reuse tilt response for this setup")
    parser.add_argument("--calibrate-only", action="store_true", help="measure tilt then return to level")
    parser.add_argument("--log", type=Path, help="write ball position, servo commands, and any moving target as CSV")
    parser.add_argument("--video", type=Path, help="record annotated webcam frames to an .avi file")
    parser.add_argument("--duration", type=float, help="trial length (default: 12 s, or entry plus one square lap)")
    parser.add_argument("--wait", type=float, default=20.0, help="seconds to wait at level for the ball")
    shape = parser.add_mutually_exclusive_group()
    shape.add_argument("--circle-radius-mm", type=float, help="follow a circle of this radius in millimetres")
    shape.add_argument("--square-side-mm", type=float, help="follow a square of this side length in millimetres")
    parser.add_argument("--circle-period", type=float, default=8.0, help="seconds per circle (default: 8)")
    parser.add_argument("--square-period", type=float, default=12.0, help="seconds per square lap (default: 12)")
    for name, value in zip(("kp", "ki", "kd"), DEFAULT_GAINS):
        parser.add_argument(f"--{name}", type=float, default=value)
    parser.add_argument("--max-offset-us", type=int, default=35, help="maximum pulse change from level")
    args = parser.parse_args()
    if args.video is not None:
        if args.calibrate_only or args.video.suffix.lower() != ".avi":
            parser.error("--video requires an .avi output and a balance or tracking trial")
        if args.log is not None and args.video.resolve() == args.log.resolve():
            parser.error("the video and CSV must use different paths")
    if args.duration is None:
        args.duration = 12.0 if args.square_side_mm is None else TRAJECTORY_START_S + args.square_period
    if not all(math.isfinite(v) and v > 0 for v in (args.duration, args.wait, args.max_offset_us)):
        parser.error("duration, wait time, and pulse limit must be positive and finite")
    if not all(math.isfinite(v) and v >= 0 for v in (args.kp, args.ki, args.kd)):
        parser.error("gains must be nonnegative and finite")
    reference = None
    if args.square_side_mm is not None:
        size, period = args.square_side_mm, args.square_period
        reach_mm = size / math.sqrt(2)
        mode = f"Tracking a square with {size:g} mm sides"
        reference = partial(square_reference, side_m=size / 1000, period_s=period)
    elif args.circle_radius_mm is not None:
        size, period = args.circle_radius_mm, args.circle_period
        reach_mm = size
        mode = f"Tracking a {size:g} mm radius circle"
    else:
        mode = "Balancing"
    following = args.square_side_mm is not None or args.circle_radius_mm is not None
    if following:
        if args.calibrate_only:
            parser.error("run tilt calibration and trajectory tracking separately")
        if not all(math.isfinite(v) and v > 0 for v in (size, period)):
            parser.error("trajectory size and period must be positive and finite")
        if args.duration <= TRAJECTORY_START_S:
            parser.error(f"trial must be longer than the {TRAJECTORY_START_S:g} s center hold and entry")
        if not math.isfinite(math.tau / period * args.duration):
            parser.error("trajectory period is too short for this trial length")
        if args.circle_radius_mm is not None:
            reference = partial(circle_reference, radius_m=size / 1000, angular_speed=math.tau / period)
    rows = []
    try:
        reuse_mix = args.mix is not None and args.mix.exists() and not args.calibrate_only
        with CameraSource(args.config) as cam, ExitStack() as media:
            if following:
                start_radius, _ = recovery_radii(cam)
                if reach_mm >= start_radius * 1000:
                    raise RuntimeError(f"trajectory must stay within {start_radius * 1000:g} mm of center")
            for _ in range(30):
                cam.read()
            if cam.frame is None or cam.frame.shape[:2] != (cam.cfg["height"], cam.cfg["width"]):
                raise RuntimeError("camera frames do not match the saved calibration")
            record = None
            if args.video is not None:
                frame_size = (cam.cfg["width"], cam.cfg["height"])
                record = media.enter_context(trial_video(args.video, frame_size))
            if not reuse_mix:
                detector = make_tag_detector()
                if tag_corners(detector, cam.frame) is None:
                    raise RuntimeError("all three AprilTags must be in view before measuring tilt")
            with StewartLink(args.port) as link:
                print(f"Arduino level pulses {link.levels} us, limits {link.limits}", flush=True)
                if not link.link():
                    raise RuntimeError("Arduino did not enter link mode")
                link.send_us(*link.levels)
                signature = {"camera": cam.cfg, "levels": list(link.levels)}
                if reuse_mix:
                    matrix = load_mix(args.mix, cam.cfg, link.levels)
                else:
                    print(f"Measuring tilt response with ±{PROBE_US} us servo moves.", flush=True)
                    matrix = calibrate(cam, link, detector)
                    if args.mix is not None:
                        args.mix.write_text(json.dumps({"setup": signature, "acceleration_per_us": matrix.tolist()}, indent=2))
                print(f"Measured tilt response in m/s² per µs:\n{matrix}", flush=True)
                if args.calibrate_only:
                    return 0
                wait_for_ball(cam, link, args.wait, near_center=following)
                print(f"{mode} for up to {args.duration:g} s. Ctrl+C levels the plate.", flush=True)
                outcome = balance(cam, link, matrix, args, rows, reference=reference, record=record)
        print(f"{outcome}; returned the plate to level.")
        if args.video is not None:
            print(f"Trial video saved to {args.video}")
        if following:
            tracking_rows = [row for row in rows if row[0] >= TRAJECTORY_START_S]
            errors = [math.hypot(row[1] - row[6], row[2] - row[7]) * 1000
                      for row in tracking_rows if row[1] is not None]
            if errors:
                rms = np.sqrt(np.mean(np.square(errors)))
                print(f"Tracked {len(errors)}/{len(tracking_rows)} frames on the trajectory. "
                      f"Tracking error RMS {rms:.1f} mm, max {max(errors):.1f} mm.")
        elif points := [(row[1], row[2]) for row in rows if row[1] is not None]:
            radii = np.linalg.norm(points, axis=1) * 1000
            print(f"Tracked {len(points)}/{len(rows)} frames. Center error median {np.median(radii):.1f} mm, max {radii.max():.1f} mm.")
        return 0 if outcome == "trial completed" else 1
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, cv2.error) as exc:
        print(f"Stopped: {exc}")
        return 1
    finally:
        if args.log is not None and rows:
            with args.log.open("w", newline="") as stream:
                writer = csv.writer(stream)
                fields = ("t_s", "x_m", "y_m", "a_us", "b_us", "c_us")
                if following:
                    fields += ("target_x_m", "target_y_m")
                writer.writerow(fields)
                writer.writerows(rows)


if __name__ == "__main__":
    raise SystemExit(main())
