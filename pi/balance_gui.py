"""Live PID tuning for the Stewart platform. Start only after clearing the plate."""

import argparse
from collections import deque
import math
from pathlib import Path
from queue import Empty, SimpleQueue
from threading import Event, Thread
import time
import tkinter as tk
from tkinter import ttk

import cv2

from balance import (DEFAULT_GAINS, PULSE_LIMIT_US, BalanceController, BallReadiness,
                     load_mix, read_sample, recovery_radii)
from camera_source import CameraSource
from stewart_link import StewartLink

ROOT = Path(__file__).resolve().parents[1]
ERRORS = (OSError, RuntimeError, ValueError, KeyError, cv2.error)


class Rig:
    """Own the camera and Arduino on one worker thread."""

    def __init__(self, args):
        self.args = args
        self.commands = SimpleQueue()
        self.status = SimpleQueue()
        self.preview = deque(maxlen=1)
        self.stop_pending = Event()
        self.shutdown = Event()
        self.link = self.controller = None
        self.commands_us = None

    def connect(self, camera, gains):
        # Check the saved camera settings before opening and resetting the Arduino.
        if camera.frame is None:
            raise RuntimeError("waiting for a camera frame")
        if camera.frame.shape[:2] != (camera.cfg["height"], camera.cfg["width"]):
            raise RuntimeError("camera resolution differs from the saved calibration")
        start_radius, stop_radius = recovery_radii(camera)
        self.link = StewartLink(self.args.port, timeout=0.06)
        if self.stop_pending.is_set() or self.shutdown.is_set():
            return
        matrix = load_mix(self.args.mix, camera.cfg, self.link.levels)
        if not self.link.link():
            raise RuntimeError("Arduino did not enter link mode")
        self.send_pulses(self.link.levels)
        self.controller = BalanceController(self.link, matrix, gains, PULSE_LIMIT_US, stop_radius_m=stop_radius)
        self.readiness = BallReadiness(start_radius)
        self.status.put(("gains", (gains, True)))
        self.status.put(("armed", f"Ready. Release the ball inside the blue ring ({start_radius * 1000:.0f} mm)."))

    def send_pulses(self, pulses):
        self.link.send_us(*pulses)
        self.commands_us = tuple(int(pulse - level) for pulse, level in zip(pulses, self.link.levels))

    def disconnect(self, reason, state="idle"):
        if self.link is not None:
            try:
                if not self.link.close():
                    reason += " Level command was not acknowledged."
            except OSError:
                reason += " Arduino connection was lost."
            finally:
                self.link = self.controller = None
        self.commands_us = None
        self.status.put((state, reason))

    def handle_commands(self, camera):
        while not self.shutdown.is_set():
            try:
                command, value = self.commands.get_nowait()
            except Empty:
                break
            if command == "stop":
                self.disconnect("Stopped.")
            elif command == "start" and self.link is None and not self.stop_pending.is_set():
                try:
                    self.connect(camera, value)
                except ERRORS as exc:
                    self.disconnect(f"Could not start. {exc}")
            elif command == "gains":
                active = self.controller is not None and not self.stop_pending.is_set()
                if active:
                    self.controller.set_gains(value)
                self.status.put(("gains", (value, active)))

    def update_control(self, sample):
        if self.controller is None or self.stop_pending.is_set() or self.shutdown.is_set():
            return False
        if self.readiness is not None:
            if not self.readiness.ready(sample):
                self.send_pulses(self.link.levels)
                return False
            self.readiness = None
            self.status.put(("active", "Balancing"))
        pulses = self.controller.step(sample)
        self.send_pulses(pulses)
        return self.controller.saturated

    def stream(self, camera):
        index = camera.cfg["camera_index"]
        device = Path(index) if isinstance(index, str) and Path(index).is_absolute() else None
        for _ in range(30):
            if self.shutdown.is_set():
                return
            camera.read()
        if camera.frame is None:
            raise RuntimeError("camera returned no frames")
        start_radius, _ = recovery_radii(camera)
        self.status.put(("idle", "Camera ready. Click Start balancing when the plate is clear."))
        since = last_frame = time.perf_counter()
        count, fps = 0, 0.0
        while not self.shutdown.is_set():
            if device is not None and not device.exists():
                raise RuntimeError("camera disconnected")
            try:
                self.handle_commands(camera)
                sample = camera.read() if self.link is None else read_sample(camera, self.link)
                saturated = self.update_control(sample)
            except ERRORS as exc:
                if self.link is None:
                    raise
                self.disconnect(f"Stopped: {exc}.")
                continue
            now = time.perf_counter()
            frame = None
            if sample is not None:
                last_frame = now
                count += 1
                guide = start_radius if self.controller is None or self.readiness is not None else None
                frame = camera.view(start_radius_m=guide)
            elif now - last_frame > 0.4:
                raise RuntimeError("camera stopped delivering frames")
            else:
                self.shutdown.wait(0.02)
            if now - since >= 1.0:
                fps, count, since = count / (now - since), 0, now
            self.preview.append((frame, sample, fps, saturated, self.commands_us))

    def run(self):
        try:
            while not self.shutdown.is_set():
                try:
                    with CameraSource(self.args.config) as camera:
                        self.stream(camera)
                except ERRORS as exc:
                    self.stop_pending.set()  # Reopening the camera never re-arms the servos.
                    self.disconnect(f"Camera unavailable. Waiting to reconnect. ({exc})", state="offline")
                    self.preview.append((None, None, 0.0, False, None))
                    self.shutdown.wait(1.0)
        finally:
            if self.link is not None:
                self.disconnect("Stopped.")


class Tuner:
    def __init__(self, root, rig):
        self.root, self.rig = root, rig
        self.worker = Thread(target=rig.run, daemon=True)
        self.closing = False
        self.image = None
        self.state = "loading"
        self.gains = [tk.StringVar(value=f"{value:g}") for value in DEFAULT_GAINS]
        self.message = tk.StringVar(value="Opening camera…")
        self.gain_message = tk.StringVar(value="Set for start: " + " / ".join(f"{value:g}" for value in DEFAULT_GAINS))
        self.position = tk.StringVar(value="Waiting for camera")
        self.pulse_message = tk.StringVar(value="Servo control idle")

        root.title("Stewart Platform — PID Tuner")
        root.configure(bg="#e8edf2")
        root.geometry(f"{min(1240, root.winfo_screenwidth() - 60)}x{min(850, root.winfo_screenheight() - 100)}")
        root.minsize(850, 580)
        style = ttk.Style(root)
        style.theme_use("clam")
        root.option_add("*Font", ("DejaVu Sans", 14))
        style.configure("TFrame", background="#e8edf2")
        style.configure("TLabel", background="#e8edf2", foreground="#142538", font=("DejaVu Sans", 14))
        style.configure("Title.TLabel", font=("DejaVu Sans", 27, "bold"))
        style.configure("Status.TLabel", font=("DejaVu Sans", 15, "bold"))
        style.configure("TButton", font=("DejaVu Sans", 14), padding=(12, 9))
        style.configure("Action.TButton", background="#096a69", foreground="white")
        style.map("Action.TButton", background=[("disabled", "#c4ccd5"), ("active", "#075f59")],
                  foreground=[("disabled", "#4b5760")])
        content = ttk.Frame(root, padding=22)
        content.pack(fill="both", expand=True)
        content.columnconfigure(0, weight=1)
        content.rowconfigure(2, weight=1)
        ttk.Label(content, text="Stewart Platform", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        status = ttk.Label(content, textvariable=self.message, style="Status.TLabel")
        status.grid(
            row=1, column=0, columnspan=2, sticky="w", pady=(6, 12))
        content.bind("<Configure>", lambda event: status.configure(wraplength=max(1, event.width - 44)))
        self.camera = tk.Canvas(content, width=1, height=1, background="#142538", highlightthickness=0)
        self.camera.grid(row=2, column=0, sticky="nsew")
        self.image_item = self.camera.create_image(0, 0)
        ttk.Label(content, textvariable=self.position).grid(row=3, column=0, columnspan=2, sticky="w", pady=(9, 0))
        ttk.Label(content, textvariable=self.pulse_message).grid(row=4, column=0, columnspan=2, sticky="w", pady=(5, 0))

        controls = ttk.Frame(content, padding=(20, 0, 0, 0))
        controls.grid(row=2, column=1, sticky="nsw")
        controls.columnconfigure(1, weight=1)
        ttk.Label(controls, text="PID gains", style="Status.TLabel").grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 10))
        for row, (label, value) in enumerate(zip(("Kp   Position", "Ki    Offset", "Kd   Damping"), self.gains), 1):
            ttk.Label(controls, text=label).grid(row=row, column=0, sticky="w", pady=4, padx=(0, 14))
            entry = ttk.Entry(controls, textvariable=value, width=8, font=("DejaVu Sans", 15))
            entry.grid(row=row, column=1, sticky="ew", pady=4)
            entry.bind("<Return>", lambda _: self.apply_gains())
        ttk.Button(controls, text="Apply gains", command=self.apply_gains).grid(row=4, columnspan=2, sticky="ew", pady=(8, 4))
        ttk.Label(controls, textvariable=self.gain_message, wraplength=270).grid(row=5, columnspan=2, sticky="w", pady=(0, 24))
        self.start_button = ttk.Button(controls, text="Start balancing", style="Action.TButton", command=self.start)
        self.start_button.grid(row=6, columnspan=2, sticky="ew", pady=(0, 8))
        self.stop_button = ttk.Button(controls, text="Stop and level   Esc", command=self.stop)
        self.stop_button.grid(row=7, columnspan=2, sticky="ew")
        self.set_state("loading", self.message.get())
        root.bind("<Escape>", lambda _: self.stop())
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.worker.start()
        root.after(32, self.refresh)

    def set_state(self, state, message):
        self.state = state
        self.message.set(message)
        self.start_button.configure(state="normal" if state == "idle" else "disabled")
        self.stop_button.configure(state="normal" if state in {"connecting", "armed", "active"} else "disabled")

    def apply_gains(self):
        try:
            values = tuple(float(value.get()) for value in self.gains)
            if not all(math.isfinite(value) and value >= 0 for value in values):
                raise ValueError
        except ValueError:
            self.gain_message.set("Enter three finite, nonnegative gains.")
            return None
        self.rig.commands.put(("gains", values))
        self.gain_message.set("Applying gains…")
        return values

    def start(self):
        gains = self.apply_gains()
        if gains is not None and self.state == "idle":
            self.rig.stop_pending.clear()
            self.set_state("connecting", "Connecting to Arduino…")
            self.rig.commands.put(("start", gains))

    def stop(self):
        if self.state in {"connecting", "armed", "active"}:
            self.rig.stop_pending.set()
            self.set_state("stopping", "Sending level command…")
            self.rig.commands.put(("stop", None))

    def refresh(self):
        while not self.closing:
            try:
                state, message = self.rig.status.get_nowait()
            except Empty:
                break
            if state == "gains":
                (kp, ki, kd), active = message
                action = "Applied" if active else "Set for start"
                self.gain_message.set(f"{action}: {kp:g} / {ki:g} / {kd:g}")
            elif self.state != "stopping" or state in {"idle", "offline"}:
                self.set_state(state, message)
        if self.rig.preview:
            frame, sample, fps, saturated, pulse_offsets = self.rig.preview.popleft()
            if frame is not None:
                room_w, room_h = self.camera.winfo_width(), self.camera.winfo_height()
                h, w = frame.shape[:2]
                scale = min(room_w / w, room_h / h)
                size = (max(1, int(w * scale)), max(1, int(h * scale)))
                if size != (w, h):
                    frame = cv2.resize(frame, size, interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                ppm = f"P6\n{size[0]} {size[1]}\n255\n".encode() + rgb.tobytes()
                self.image = tk.PhotoImage(data=ppm, format="PPM")
                self.camera.coords(self.image_item, room_w // 2, room_h // 2)
                self.camera.itemconfigure(self.image_item, image=self.image)
            elif self.state == "offline":
                self.camera.itemconfigure(self.image_item, image="")
                self.image = None
            if sample and sample[0]:
                _, x, y, _ = sample
                status = f"X {x * 1000:+.1f} mm     Y {y * 1000:+.1f} mm     Error {math.hypot(x, y) * 1000:.1f} mm"
            else:
                status = "Ball not detected" if sample else "No camera frame"
            self.position.set(f"{status}     {fps:.1f} fps")
            if pulse_offsets is None:
                self.pulse_message.set("Servo control idle")
            else:
                a, b, c = pulse_offsets
                limit = "     Pulse limit reached" if saturated else ""
                self.pulse_message.set(f"Command relative to level     A {a:+d}     B {b:+d}     C {c:+d} µs{limit}")
        if self.closing and not self.worker.is_alive():
            self.root.destroy()
        else:
            self.root.after(32, self.refresh)

    def close(self):
        self.closing = True
        self.set_state("closing", "Closing…")
        self.rig.stop_pending.set()
        self.rig.shutdown.set()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--config", type=Path, default=ROOT / "logs" / "camera-c270.json")
    parser.add_argument("--mix", type=Path, default=ROOT / "logs" / "balance-c270-mix.json")
    args = parser.parse_args()
    root = tk.Tk()
    Tuner(root, Rig(args))
    root.mainloop()


if __name__ == "__main__":
    main()
