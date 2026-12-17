"""KINETIQ Stage 12 tracker (forked from the Stage 5 tracker).

NOTE: this file used to be an exact leftover copy of tracking.py (Stage 5).
Its internal close-range STOP threshold was still the old 0.125 value,
which fired BEFORE stage12.py's own close-approach phase (CLOSE_ENTRY=.045
to STOP_RATIO=.18) ever got a chance to run. Raised to match STOP_RATIO
below so the Stage 12 creep/touch-step logic in stage12.py is the one
authority that decides when to stop, not this tracker.
"""
import argparse
from dataclasses import replace
import math
import time
import cv2
import numpy as np

from .camera import CameraReader
from .config import load_settings
from .vision import BallDetector, annotate
from .__main__ import decode

FRESH = 0.35
REACQUIRE = 0.6
MIN_RANGE = 35
MAX_RANGE = 150
MAX_PULSES = 8
ARM_SECONDS = 20


class Tracker:

    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor = None
        self.smooth = None
        self.seen = 0.0
        self.last = -1
        self.count = 0
        self.action = 'STOP'

    def update(self, target, seq, now, width, deadband):

        if seq == self.last:
            return self.action

        self.last = seq

        if (
            self.anchor is not None
            and now-self.seen > REACQUIRE
        ):
            self.anchor = self.smooth = None
            self.count = 0

        if target is None:
            self.count = 0
            self.action = 'STOP'
            return self.action

        if self.anchor is not None:

            p = self.anchor

            jump = math.hypot(
                target.x-p.x,
                target.y-p.y
            )

            ratio = target.radius/max(p.radius,1.0)

            if (
                jump > max(30.0,2*p.radius)
                or not 0.55 <= ratio <= 1.8
            ):
                self.count = 0
                self.action = 'STOP'
                return self.action

        self.anchor = target
        self.seen = now

        p = self.smooth or target

        self.smooth = replace(
            target,
            x=0.55*target.x+0.45*p.x,
            y=0.55*target.y+0.45*p.y,
            radius=0.55*target.radius+0.45*p.radius
        )

        raw = target.direction(width,deadband)

        smooth = self.smooth.direction(
            width,deadband
        )

        close = max(
            target.diameter,
            self.smooth.diameter
        ) >= 0.18*width

        if close or raw != smooth:
            action = 'STOP'
        elif raw == 'CENTRE':
            action = 'FORWARD'
        else:
            action = raw

        self.count = (
            min(3,self.count+1)
            if action==self.action and action!='STOP'
            else int(action!='STOP')
        )

        self.action = action

        return action

    def ready(self):
        return self.count >= 3 and self.action!='STOP'


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        '--host',default=load_settings().camera.host
    )

    parser.add_argument(
        '--bench',action='store_true'
    )

    args = parser.parse_args()

    s = load_settings()

    s = replace(
        s,camera=replace(s.camera,host=args.host)
    )

    if args.bench:
        if input(
            'Wheels OFF floor. Type BENCH: '
        ).strip().upper() != 'BENCH':
            return

    detector = BallDetector(s.vision)
    tracker = Tracker()
    camera = CameraReader(s.camera).start()

    link = None
    used = False
    pulses = 0
    end = 0.0
    distance = None
    status = 'PREVIEW - MOTORS OFF'

    frame = target = None
    last = -1
    count = 0
    fps = 0.0
    tick = time.monotonic()

    name = 'KINETIQ | Stage 5'

    def observe():

        nonlocal frame,target,last,count

        snap = camera.snapshot()
        now = time.monotonic()

        if (
            snap.status != 'CONNECTED'
            or snap.jpeg is None
            or now-snap.received_at > FRESH
        ):
            frame = target = None
            tracker.reset()
            return None

        if snap.sequence != last:

            last = snap.sequence

            frame = decode(
                snap.jpeg,
                s.camera.mirror_horizontal
            )

            if frame is None:
                target = None
                tracker.reset()
                return None

            target,_ = detector.detect(frame)

            count += 1

            tracker.update(
                target,last,now,
                frame.shape[1],
                s.vision.centre_deadband
            )

        if time.monotonic()-snap.received_at > FRESH:
            frame = target = None
            tracker.reset()
            return None

        return snap

    try:

        cv2.namedWindow(name,cv2.WINDOW_NORMAL)
        cv2.resizeWindow(name,800,600)

        while True:

            snap = observe()
            now = time.monotonic()

            if now-tick >= 1:
                fps = count/(now-tick)
                count = 0
                tick = now

            canvas = (
                annotate(frame,target,s.vision,fps)
                if frame is not None
                else np.zeros((600,800,3),np.uint8)
            )

            plan = (
                tracker.action
                if tracker.ready() and snap is not None
                else 'STOP'
            )

            h,w = canvas.shape[:2]

            cv2.rectangle(
                canvas,(0,h-82),(w,h),
                (20,20,20),-1
            )

            range_text = (
                distance if distance is not None else '--'
            )

            lines = (
                f'PLAN: {plan} | Lock: {tracker.count}/3'
                f' | Range: {range_text} cm',
                f'{status} | Pulses: {pulses}/{MAX_PULSES}',
                'A: arm bench | Q: quit'
            )

            for i,text in enumerate(lines):

                cv2.putText(
                    canvas,text,
                    (10,h-57+i*25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.52,(0,255,255),1,cv2.LINE_AA
                )

            cv2.imshow(name,canvas)

            key = cv2.waitKey(15)&255

            if (
                key in (ord('q'),ord('Q'),27)
                or cv2.getWindowProperty(
                    name,cv2.WND_PROP_VISIBLE
                ) < 1
            ):
                break

            if (
                args.bench and not used
                and key in (ord('a'),ord('A'))
            ):

                from .motors import MotorLink

                used = True
                link = MotorLink(args.host)
                link.stop()

                end = time.monotonic()+ARM_SECONDS

                tracker.reset()
                last = -1
                status = 'BENCH ARMED'

                print('Initial STOP acknowledged',flush=True)

                continue

            if link is None:
                continue

            link.read(0)

            if (
                snap is None
                or now >= end
                or pulses >= MAX_PULSES
            ):
                link.close()
                link = None
                status = 'DISARMED'
                continue

            if plan == 'STOP':
                continue

            distance = link.distance()

            if not MIN_RANGE <= distance <= MAX_RANGE:

                print(
                    f'RANGE STOP: {distance} cm',
                    flush=True
                )

                link.close()
                link = None
                status = 'RANGE STOP - DISARMED'
                continue

            current = observe()

            if (
                current is None
                or current.sequence == snap.sequence
                or not tracker.ready()
                or tracker.action != plan
                or time.monotonic() >= end
            ):
                continue

            if (
                cv2.waitKey(1)&255
                in (ord('q'),ord('Q'),27)
                or cv2.getWindowProperty(
                    name,cv2.WND_PROP_VISIBLE
                ) < 1
            ):
                break

            if (
                time.monotonic()
                -current.received_at > FRESH
            ):
                continue

            print(
                f'PULSE {pulses+1}: {plan}, '
                f'range={distance} cm',
                flush=True
            )

            link.pulse(plan)
            link.stop()

            pulses += 1

            print(
                'Movement and STOP acknowledged',
                flush=True
            )

            tracker.reset()
            last = camera.snapshot().sequence
            frame = target = None

    finally:

        if link is not None:
            link.close()

        camera.stop()
        cv2.destroyAllWindows()

        print(
            f'Finished. Acknowledged pulses: {pulses}',
            flush=True
        )


if __name__ == '__main__':
    main()

