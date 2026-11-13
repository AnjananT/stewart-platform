"""Ball position on the plate from a webcam: the 2D PositionSource.

    python camera_source.py     # live view with the detection, x/y and frame rate (q to quit)

Calibrate first with camera_cal.py, which writes camera.json.

Detection is unchanged from the beam: HSV threshold -> blobs -> the round one of about the right
size. What changed is everything downstream of the pixel coordinate. The beam projected onto a line
between two clicked points; the plate needs a 2D mapping, and the region of interest becomes the
plate disc instead of a band, so orange things off the plate are ignored.

Axes: origin at the plate centre, +x right in the image, +y UP (image rows are flipped). Which
physical direction that is does not matter and is not worth agreeing in advance: the leg -> ball
direction mapping gets measured end to end later, which absorbs the camera's rotation, the leg
positions and every sign convention in one go.

Scale assumes the camera looks roughly straight down, so the plate images as a circle and one
metres-per-pixel number works everywhere on it. A camera at a noticeable angle images the plate as
an ellipse and needs a homography instead; the live view draws the calibrated rim so you can see
whether that assumption is holding.
"""
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

CONFIG = Path(__file__).parent / "camera.json"
DEFAULT_BALL_RADIUS_M = 0.020    # 40 mm ping pong ball, same as the beam


def open_camera(index, width=640, height=480, fps=30, exposure=None):
    backend = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY   # DSHOW opens much faster
    cap = cv2.VideoCapture(index, backend)
    if not cap.isOpened():
        raise RuntimeError(f"can't open camera {index}")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)    # newest frame, not a queue of stale ones
    if exposure is not None:
        set_exposure(cap, exposure)
    return cap


def set_exposure(cap, value):
    """Fixed exposure. Auto exposure stretches frames in dim scenes: a C270 drops to 16.5 fps above
    ~33 ms, and frame rate is loop delay, which is what limits the camera-sensed PID.

    Units are the backend's: DSHOW (Windows) = log2(seconds), so -5 = 31 ms; V4L2 (Pi) = 100 us steps.
    """
    if sys.platform != "win32":
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)    # V4L2: 1 = manual; DSHOW goes manual when set
    cap.set(cv2.CAP_PROP_EXPOSURE, value)


def blobs(mask):
    """Every blob as ((x, y), radius, roundness). Roundness = convex hull area / enclosing circle
    area: 1 for a disk, 0.5 for a half-lit ball, ~0.2 for a strip."""
    out = []
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        center, r = cv2.minEnclosingCircle(contour)
        if r >= 3:
            out.append((center, r, cv2.contourArea(cv2.convexHull(contour)) / (np.pi * r * r)))
    return out


def is_ball(r, roundness, radius_px=None):
    if radius_px and not 0.5 * radius_px <= r <= 1.6 * radius_px:
        return False
    return r >= 5 and roundness >= 0.4


def find_ball(frame, lower_hsv, upper_hsv, roi=None, radius_px=None):
    """Returns (((x, y), radius) in pixels or None, mask).

    Only round blobs about the ball's size count: a ball-coloured patch of plate, a hand, or glare
    must not be mistaken for the ball.
    """
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(lower_hsv, np.uint8), np.array(upper_hsv, np.uint8))
    if roi is not None:
        mask &= roi
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, None, iterations=2)   # erode then dilate: drops specks
    balls = [(c, r) for c, r, roundness in blobs(mask) if is_ball(r, roundness, radius_px)]
    return (max(balls, key=lambda b: b[1]) if balls else None), mask


def plate_radius_px(center_px, rim_px):
    return float(np.hypot(*np.subtract(rim_px, center_px)))


def plate_roi(shape, center_px, rim_px, inset=0.97):
    """The plate disc, very slightly inset so the rim itself is not part of the search."""
    roi = np.zeros(shape[:2], np.uint8)
    r = int(inset * plate_radius_px(center_px, rim_px))
    cv2.circle(roi, (int(center_px[0]), int(center_px[1])), r, 255, -1)
    return roi


def plate_xy_m(px, center_px, m_per_px):
    """Pixel -> metres on the plate. Origin at the centre, +x right, +y UP."""
    return ((px[0] - center_px[0]) * m_per_px,
            -(px[1] - center_px[1]) * m_per_px)       # image rows grow downward


class CameraSource:
    """2D PositionSource.

    read() -> (valid, x_m, y_m, t_s), or None if no frame arrived.
    Metres, origin at the plate centre. valid=False when the ball is not found.
    """

    def __init__(self, config_path=CONFIG):
        self.cfg = json.loads(Path(config_path).read_text())
        c = self.cfg
        self.cap = open_camera(c["camera_index"], c["width"], c["height"], exposure=c.get("exposure"))
        self.center_px = c["center_px"]
        self.m_per_px = c["plate_radius_m"] / plate_radius_px(c["center_px"], c["rim_px"])
        self.ball_radius_m = c.get("ball_radius_m", DEFAULT_BALL_RADIUS_M)
        self.radius_px = self.ball_radius_m / self.m_per_px
        self.roi = None                  # built from the first frame's size
        self.frame = self.ball = None    # last frame and detection, for the live view

    def read(self):
        ok, frame = self.cap.read()
        t = time.perf_counter()
        if not ok:
            return None
        c = self.cfg
        if self.roi is None:
            self.roi = plate_roi(frame.shape, c["center_px"], c["rim_px"])
        self.frame = frame
        self.ball, _ = find_ball(frame, c["lower_hsv"], c["upper_hsv"], self.roi, self.radius_px)
        if self.ball is None:
            return False, 0.0, 0.0, t
        x, y = plate_xy_m(self.ball[0], self.center_px, self.m_per_px)
        return True, x, y, t

    def view(self, target_m=None):
        """Annotated copy of the latest frame: plate rim, detected ball, and a target if given."""
        frame, c = self.frame, self.cfg
        if frame is None:
            return None
        view = frame.copy()
        cx, cy = int(self.center_px[0]), int(self.center_px[1])
        r = int(plate_radius_px(c["center_px"], c["rim_px"]))
        cv2.circle(view, (cx, cy), r, (255, 255, 255), 1)
        cv2.drawMarker(view, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 10, 1)
        if target_m is not None:
            tx = int(cx + target_m[0] / self.m_per_px)
            ty = int(cy - target_m[1] / self.m_per_px)
            cv2.drawMarker(view, (tx, ty), (255, 0, 255), cv2.MARKER_CROSS, 24, 2)
        if self.ball is not None:
            (bx, by), br = self.ball
            cv2.circle(view, (int(bx), int(by)), int(br), (0, 255, 0), 2)
            cv2.circle(view, (int(bx), int(by)), 3, (0, 255, 0), -1)
        return view

    def close(self):
        self.cap.release()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def main():
    with CameraSource() as cam:
        n, t0, fps = 0, time.perf_counter(), 0.0
        while True:
            s = cam.read()
            if s is None:
                print("no frame from the camera")
                continue
            valid, x, y, t = s
            n += 1
            if t - t0 >= 1.0:
                fps, n, t0 = n / (t - t0), 0, t

            view = cam.view()
            text = (f"x {x * 1000:+6.1f}  y {y * 1000:+6.1f} mm   {fps:4.1f} fps" if valid
                    else f"no ball   {fps:4.1f} fps")
            cv2.putText(view, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imshow("camera_source (q to quit)", view)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
