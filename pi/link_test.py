"""Check the Mega link from Python before closing any loop. This is bring-up step 5.

    python link_test.py COM8            # the full sequence
    python link_test.py COM8 --tilt 40  # bigger test tilt, in us (default 30, about 3 degrees)
    python link_test.py COM8 --hold     # just hold level until Ctrl+C, to check for drift or buzz

What it proves, in order:
    1. I and U agree with config.h, so both sides share one calibration
    2. S actually moves each leg, one at a time, by a known amount
    3. all three hold level together
    4. the firmware watchdog levels the plate within 200 ms of the feed stopping

Close the PlatformIO serial monitor first: only one program can hold the port.
"""
import argparse
import time

from stewart_link import FEED_HZ, WATCHDOG_S, StewartLink

LEG = "ABC"


def feed(link, us, seconds):
    """Hold these pulse widths, resending fast enough to keep the watchdog fed."""
    period = 1.0 / FEED_HZ
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        link.send_us(*us)
        link.drain()
        time.sleep(period)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="COMx on Windows, /dev/ttyACM0 on the Pi")
    ap.add_argument("--tilt", type=int, default=30, metavar="US",
                    help="how far to move each leg in the per-leg test (default 30)")
    ap.add_argument("--hold", action="store_true", help="just hold level until Ctrl+C")
    args = ap.parse_args()

    with StewartLink(args.port) as link:
        print(f"levels  {link.levels}")
        for i, (lo, hi) in enumerate(link.limits):
            print(f"  leg {LEG[i]}  clamp {lo}..{hi} us"
                  f"   room {link.levels[i] - lo} up / {hi - link.levels[i]} down")

        applied = link.applied()
        print(f"applied {applied}")
        if applied != link.levels:
            print("  note: applied does not match the levels, so something has moved the legs")

        if not link.link():
            raise SystemExit("the Mega did not acknowledge L")
        print(f"link mode on. Watchdog levels after {WATCHDOG_S * 1000:.0f} ms without an S.")

        level = list(link.levels)

        if args.hold:
            print("holding level, Ctrl+C to stop")
            try:
                while True:
                    feed(link, level, 1.0)
                    print(f"  applied {link.applied()}   watchdog trips {link.timeouts}", end="\r")
            except KeyboardInterrupt:
                print()
            return

        print("\nholding all three at level for 2 s")
        feed(link, level, 2.0)
        print(f"  applied {link.applied()}")

        # One leg at a time. Decreasing us raises the arm on every leg (sign -1 throughout), so a
        # positive --tilt lowers the one being tested and that corner of the plate should drop.
        for i in range(3):
            target = list(level)
            target[i] = level[i] + args.tilt
            hit = link.saturated(target)
            note = f"   CLAMPED on {[LEG[j] for j in hit]}" if hit else ""
            print(f"leg {LEG[i]}: {level[i]} -> {target[i]} us, that corner should drop{note}")
            feed(link, target, 1.2)
            print(f"  applied {link.applied()}")
            feed(link, level, 0.8)

        print("\nback to level")
        feed(link, level, 1.0)

        # Stop feeding and let the watchdog act. Nothing is sent for well over the timeout.
        before = link.timeouts
        print(f"\nstopping the feed for 1 s: the plate should level within {WATCHDOG_S * 1000:.0f} ms")
        time.sleep(1.0)
        link.drain()
        fired = link.timeouts > before
        print(f"  watchdog {'FIRED, as it should' if fired else 'DID NOT FIRE -- investigate'}")
        print(f"  applied {link.applied()}  (expect the levels {link.levels})")

    print("\nport closed, O sent, legs levelled")


if __name__ == "__main__":
    main()
