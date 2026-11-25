"""Calibrate the camera for the plate: ball colour and plate geometry. Writes camera.json.

    python camera_cal.py                     # camera 0
    python camera_cal.py --cam 1             # a USB webcam on a laptop that has a built-in one
    python camera_cal.py --config path.json  # read and update a separate calibration
    python camera_cal.py --radius-mm 100     # real plate radius (default: the saved value)

Order of work:
  1. Exposure: - and = until the ball looks orange rather than washed out, and the fps stays at 30.
     Auto exposure stretches frames in a dim scene, and frame time is loop delay the PID has to live
     with, so a fixed short exposure is worth more here than a pretty picture.
  2. LEFT-click the ball several times, on its lit side and its shaded side, to sample its colour.
     Watch the mask window: the ball should be a solid white blob and nothing else should be white.
  3. RIGHT-click the plate CENTRE, then RIGHT-click any point on the plate RIM. The white circle
     should land on the rim. --radius-mm must match the real plate, or every position is scaled wrong.
  4. q to save and quit, r to clear the colour samples and start again.

In the camera window every blob is labelled with its radius and roundness: green is taken as the
ball, red is rejected. The cyan circle is the size the ball should be at the current scale; if the
real ball does not match it, the radius or the rim click is wrong.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from camera_source import (CONFIG, DEFAULT_BALL_RADIUS_M, ball_search_mask, blobs, inside_plate,
                           is_ball, open_camera, plate_radius_px, set_exposure)

HSV_MARGIN = np.array([6, 60, 60])        # how far around the sampled colours to open the window


def load(config_path=CONFIG):
    if config_path.exists():
        return json.loads(config_path.read_text())
    return {"camera_index": 0, "width": 640, "height": 480, "exposure": -5,
            "lower_hsv": [0, 120, 80], "upper_hsv": [25, 255, 255],
            "center_px": [320, 240], "rim_px": [520, 240],
            "plate_radius_m": 0.10, "ball_radius_m": DEFAULT_BALL_RADIUS_M}


class Cal:
    def __init__(self, cfg):
        self.cfg = cfg
        self.samples = []            # HSV pixels clicked on the ball
        self.center = list(cfg["center_px"])
        self.rim = list(cfg["rim_px"])
        self.next_right = 0          # 0 = centre, 1 = rim
        self.hsv = None

    def on_mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and self.hsv is not None:
            self.samples.append(self.hsv[y, x].astype(int))
            print(f"  colour sample {len(self.samples)}: HSV {self.hsv[y, x]}")
        elif event == cv2.EVENT_RBUTTONDOWN:
            if self.next_right == 0:
                self.center = [x, y]
                print(f"  plate centre {self.center}  -- now right-click the RIM")
            else:
                self.rim = [x, y]
                r = plate_radius_px(self.center, self.rim)
                print(f"  plate rim {self.rim}   radius {r:.0f} px")
            self.next_right ^= 1

    def bounds(self):
        if not self.samples:
            return np.array(self.cfg["lower_hsv"]), np.array(self.cfg["upper_hsv"])
        s = np.array(self.samples)
        lo = np.clip(s.min(axis=0) - HSV_MARGIN, [0, 0, 0], [179, 255, 255])
        hi = np.clip(s.max(axis=0) + HSV_MARGIN, [0, 0, 0], [179, 255, 255])
        return lo.astype(int), hi.astype(int)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cam", type=int, default=None, help="camera index")
    ap.add_argument("--config", type=Path, default=CONFIG, help="camera calibration to read and update")
    ap.add_argument("--radius-mm", type=float, default=None, help="real plate radius in mm")
    args = ap.parse_args()

    cfg = load(args.config)
    if args.cam is not None:
        cfg["camera_index"] = args.cam
    if args.radius_mm is not None:
        cfg["plate_radius_m"] = args.radius_mm / 1000.0

    cal = Cal(cfg)
    exposure = cfg.get("exposure", -5)
    cap = open_camera(cfg["camera_index"], cfg["width"], cfg["height"],
                      exposure=exposure, fourcc=cfg.get("fourcc"))
    cv2.namedWindow("camera")
    cv2.setMouseCallback("camera", cal.on_mouse)
    print(__doc__)

    while True:
        ok, frame = cap.read()
        if not ok:
            print("no frame")
            continue
        cal.hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lo, hi = cal.bounds()

        r_px = plate_radius_px(cal.center, cal.rim)
        m_per_px = cfg["plate_radius_m"] / max(r_px, 1.0)
        ball_px = cfg.get("ball_radius_m", DEFAULT_BALL_RADIUS_M) / m_per_px
        plate = (cal.center, r_px)
        roi = ball_search_mask(frame.shape, plate, ball_px)
        mask = cv2.inRange(cal.hsv, lo.astype(np.uint8), hi.astype(np.uint8)) & roi
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, None, iterations=2)

        view = frame.copy()
        cv2.circle(view, tuple(map(int, cal.center)), int(r_px), (255, 255, 255), 1)
        cv2.drawMarker(view, tuple(map(int, cal.center)), (255, 255, 255), cv2.MARKER_CROSS, 12, 1)
        cv2.circle(view, (40, 60), int(ball_px), (255, 255, 0), 1)       # expected ball size
        for (bx, by), r, roundness in blobs(mask):
            good = is_ball(r, roundness, ball_px) and inside_plate((bx, by), plate)
            cv2.circle(view, (int(bx), int(by)), int(r), (0, 255, 0) if good else (0, 0, 255), 2)
            cv2.putText(view, f"{r:.0f} {roundness:.2f}", (int(bx) + 8, int(by)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0) if good else (0, 0, 255), 1)
        cv2.putText(view, f"exp {exposure}  samples {len(cal.samples)}  "
                          f"scale {m_per_px * 1000:.2f} mm/px  "
                          f"next right-click: {'CENTRE' if cal.next_right == 0 else 'RIM'}",
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        cv2.imshow("camera", view)
        cv2.imshow("mask", mask)

        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        if k == ord("r"):
            cal.samples.clear()
            print("  colour samples cleared")
        if k in (ord("-"), ord("=")):
            if exposure is None:
                exposure = round(cap.get(cv2.CAP_PROP_EXPOSURE))
            exposure += -1 if k == ord("-") else 1
            set_exposure(cap, exposure)
            print(f"  exposure {exposure}")

    lo, hi = cal.bounds()
    cfg.update(exposure=exposure,
               lower_hsv=[int(v) for v in lo], upper_hsv=[int(v) for v in hi],
               center_px=[int(v) for v in cal.center], rim_px=[int(v) for v in cal.rim])
    cfg.setdefault("ball_radius_m", DEFAULT_BALL_RADIUS_M)
    args.config.write_text(json.dumps(cfg, indent=2))
    cap.release()
    cv2.destroyAllWindows()

    r_px = plate_radius_px(cfg["center_px"], cfg["rim_px"])
    print(f"\nwrote {args.config}")
    print(f"  plate {cfg['plate_radius_m'] * 1000:.0f} mm radius = {r_px:.0f} px"
          f"  ({cfg['plate_radius_m'] / r_px * 1000:.2f} mm/px)")
    print(f"  HSV {cfg['lower_hsv']} .. {cfg['upper_hsv']}")
    print(f'check it with:  python camera_source.py --config "{args.config}" --mask')


if __name__ == "__main__":
    main()
