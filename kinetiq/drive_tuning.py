"""KINETIQ Stage 6.1 - Adaptive pulse tuning and diagnostics."""
import time

from . import drive, vision
from .motion_overlay import MotionOverlay

original_range = drive.range_safe
original_pulse = drive.pulse_ms

latest_range = None
last_range_log = 0.0


def checked_range(a, b):

    global latest_range, last_range_log

    safe = original_range(a, b)

    latest_range = min(a, b) if safe else None

    now = time.monotonic()

    if not safe and now-last_range_log >= 1.0:

        if min(a,b) < drive.CLEAR_CM:
            reason = "OBSTACLE TOO CLOSE"

        elif max(a,b) >= 150:
            reason = "RANGE UNKNOWN"

        else:
            reason = "INCONSISTENT RANGE"

        print(
            f"HOLD: {reason} | {a}/{b} cm",
            flush=True
        )

        last_range_log = now

    return safe


def adaptive_pulse(observation):

    base = original_pulse(observation)

    if observation.plan != "FORWARD":
        return base

    if latest_range is None or latest_range < 80:
        return base

    ball_factor = max(
        0., min(
            1., (.07-observation.diameter)/.045
        )
    )

    range_factor = max(
        0., min(
            1., (latest_range-80)/40
        )
    )

    duration = min(
        350,
        round(base+100*ball_factor*range_factor)
    )

    if duration > base:

        print(
            f"FAR TARGET BOOST: {base} -> "
            f"{duration} ms",
            flush=True
        )

    return duration


class TunedDrive(drive.Drive):

    def run(self):

        global latest_range, last_range_log

        latest_range = None
        last_range_log = 0.
        self.last_hold_log = 0.

        start = time.monotonic()

        try:
            super().run()

        finally:

            elapsed = time.monotonic()-start

            print(
                f"Session duration: {elapsed:.1f} seconds",
                flush=True
            )

    def report(self, status, ranges=None):

        super().report(status, ranges)

        now = time.monotonic()

        if (
            status == "HOLD - NO RELIABLE TARGET"
            and now-getattr(
                self,"last_hold_log",0.
            ) >= 2.0
        ):

            print(
                "HOLD: WAITING FOR VISUAL LOCK",
                flush=True
            )

            self.last_hold_log = now


def main():

    drive.range_safe = checked_range
    drive.pulse_ms = adaptive_pulse
    drive.Drive = TunedDrive

    vision.annotate = MotionOverlay(
        vision.annotate
    )

    print(
        "KINETIQ STAGE 6.1 - ADAPTIVE DRIVING",
        flush=True
    )

    drive.main()


if __name__ == "__main__":
    main()
