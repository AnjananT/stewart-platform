"""Capture hardware controller samples and the settings required to reproduce a run."""

import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import tempfile


FIELDS = (
    "t_s", "phase", "frame_received", "ball_x_mm", "ball_y_mm",
    "target_x_mm", "target_y_mm", "target_vx_mm_s", "target_vy_mm_s",
    "servo_a_us", "servo_b_us", "servo_c_us", "pulse_limited",
)
MAX_SAMPLES = 18_000


class RunCapture:
    def __init__(self, mode, started, ball, path, settings, camera, matrix, levels):
        timestamp = datetime.now(timezone.utc)
        self.name = f"{timestamp:%Y%m%dT%H%M%S.%fZ}-{mode}"
        self.started = started
        self.samples = []
        self.metadata = {
            "schema_version": 1,
            "started_utc": timestamp.isoformat(),
            "mode": mode,
            "release_mm": [v * 1000 for v in ball],
            "path_mm": [[v * 1000 for v in point] for point in path],
            "settings": settings.copy(),
            "camera": camera.copy(),
            "acceleration_per_us": matrix.tolist(),
            "resting_pulses_us": list(levels),
            "changes": [],
            "truncated": False,
        }

    def change(self, now, name, values):
        self.metadata["changes"].append({"t_s": now - self.started, name: values.copy()})

    def add(self, now, phase, sample, target, velocity, pulses, saturated):
        if len(self.samples) >= MAX_SAMPLES:
            self.metadata["truncated"] = True
            return
        measured = (None, None)
        if sample is not None:
            now = sample[3]
            if sample[0]:
                measured = tuple(1000 * v for v in sample[1:3])
        self.samples.append((
            now - self.started, phase, int(sample is not None), *measured,
            *(1000 * v for v in target), *(None if v is None else 1000 * v for v in velocity),
            *pulses, None if saturated is None else int(saturated),
        ))

    def save(self, directory, reason):
        destination = directory / self.name
        directory.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=directory, prefix=".capture-") as staging:
            staging = Path(staging)
            with (staging / "samples.csv").open("w", newline="") as output:
                writer = csv.writer(output)
                writer.writerow(FIELDS)
                writer.writerows(self.samples)
            metadata = self.metadata | {"stop_reason": reason, "sample_count": len(self.samples)}
            (staging / "run.json").write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n")
            staging.rename(destination)
        return destination
