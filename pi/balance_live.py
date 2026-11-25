"""Balance continuously and pick the ball up again after it is removed."""

import argparse
import math
from pathlib import Path
import signal
import time

from balance import (DEFAULT_GAINS, PULSE_LIMIT_US, BalanceController, BalanceStopped,
                     BallReadiness, load_mix, read_sample)
from camera_source import CameraSource
from stewart_link import StewartLink

ROOT = Path(__file__).resolve().parents[1]


def run_session(camera, link, matrix):
    radius = camera.cfg["plate_radius_m"]
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError("the calibrated plate radius must be positive")
    readiness = BallReadiness(radius)
    controller = None
    last_frame = time.perf_counter()
    link.send_us(*link.levels)
    print(f"Ready. Release the ball on the plate (radius {radius * 1000:g} mm). Ctrl+C stops.", flush=True)
    while True:
        sample = read_sample(camera, link)
        if sample is not None:
            last_frame = time.perf_counter()
        elif time.perf_counter() - last_frame > 0.4:
            raise RuntimeError("camera stopped delivering frames")
        if controller is None:
            if sample is None or not sample[0] or math.hypot(*sample[1:3]) >= radius:
                sample = None
            if not readiness.ready(sample):
                link.send_us(*link.levels)
                if sample is None:
                    time.sleep(0.005)
                continue
            controller = BalanceController(link, matrix, DEFAULT_GAINS, PULSE_LIMIT_US, stop_radius_m=radius)
            print(f"Balancing from {math.hypot(*sample[1:3]) * 1000:.0f} mm off center.", flush=True)
        try:
            pulses = controller.step(sample)
        except BalanceStopped as exc:
            link.send_us(*link.levels)
            controller = None
            readiness = BallReadiness(radius)
            print(f"{str(exc).capitalize()}. Holding level and waiting for the ball.", flush=True)
        else:
            link.send_us(*pulses)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0", help="Arduino serial port")
    parser.add_argument("--config", type=Path, default=ROOT / "logs" / "camera-c270.json")
    parser.add_argument("--mix", type=Path, default=ROOT / "logs" / "balance-c270-mix.json")
    args = parser.parse_args()
    for path in (args.config, args.mix):
        if not path.is_file():
            parser.error(f"calibration file not found: {path}")

    def stop(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    print(f"Continuous balance. Kp {DEFAULT_GAINS[0]:g}, Ki {DEFAULT_GAINS[1]:g}, Kd {DEFAULT_GAINS[2]:g}.", flush=True)
    last_error = None
    try:
        while True:
            try:
                with CameraSource(args.config) as camera:
                    for _ in range(30):
                        camera.read()
                    if camera.frame is None:
                        raise RuntimeError("camera returned no frames. Close other camera previews")
                    if camera.frame.shape[:2] != (camera.cfg["height"], camera.cfg["width"]):
                        raise ValueError("camera resolution differs from the saved calibration")
                    with StewartLink(args.port, timeout=0.06) as link:
                        try:
                            matrix = load_mix(args.mix, camera.cfg, link.levels)
                        except (RuntimeError, OSError, ValueError, KeyError) as exc:
                            raise ValueError(f"could not use saved tilt calibration: {exc}") from exc
                        if not link.link():
                            raise RuntimeError("Arduino did not enter link mode")
                        last_error = None
                        run_session(camera, link, matrix)
            except (OSError, RuntimeError) as exc:
                error = str(exc)
                if error != last_error:
                    print(f"{error}. Retrying the connection.", flush=True)
                    last_error = error
                time.sleep(1.0)
    except KeyboardInterrupt:
        print("Continuous balance stopped.", flush=True)
    except ValueError as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
