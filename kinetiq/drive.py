"""KINETIQ Stage 6 - supervised adaptive driving."""
import argparse
from dataclasses import dataclass, replace
import threading
import time

FRESH = .35
CLEAR_CM = 40
MAX_PULSES = 20
# BUGFIX: 45s counted from the moment you press A was force-disarming the
# whole session mid-test -- lock acquisition alone can eat 30-40s of that
# when the ball/lighting is jittery, leaving no time to actually move the
# ball and watch search run. Raised to give a full test cycle real headroom.
SESSION_S = 150
PWM = 255  # raised to max motor driver duty

DIRECTIONS = {
    'LEFT': 1,
    'RIGHT': 2,
    'FORWARD': 3
}


@dataclass(frozen=True)
class Observation:
    seq: int = -1
    at: float = 0.
    plan: str = 'STOP'
    x: float = .5
    diameter: float = 0.


def valid(o, now):
    return (
        o.plan in DIRECTIONS
        and 0 <= now-o.at <= FRESH
        and 0 < o.diameter < .125
    )


def range_safe(a, b):
    return (
        CLEAR_CM <= a < 150
        and CLEAR_CM <= b < 150
        and abs(a-b) <= 20
    )


def pulse_ms(o):

    if o.plan == 'FORWARD':
        factor = max(
            0., min(1., (.125-o.diameter)/.10)
        )
        return round(180+70*factor)

    if o.plan in ('LEFT', 'RIGHT'):
        factor = max(
            0., min(1., (abs(o.x-.5)-.10)/.40)
        )
        return round(120+80*factor)

    raise ValueError('STOP is not a movement')


def self_test():

    now = 100.
    o = Observation(1,now,'FORWARD',.5,.03)

    assert valid(o,now+.1)
    assert not valid(o,now+.36)
    assert not valid(replace(o,plan='STOP'),now)
    assert not valid(replace(o,diameter=.125),now)

    assert pulse_ms(o) > pulse_ms(
        replace(o,diameter=.10)
    )

    assert 180 <= pulse_ms(o) <= 250

    assert pulse_ms(
        replace(o,plan='LEFT',x=.05)
    ) > pulse_ms(
        replace(o,plan='LEFT',x=.35)
    )

    assert range_safe(55,60)
    assert not range_safe(39,60)
    assert not range_safe(150,150)
    assert not range_safe(80,110)
    assert not range_safe(0,60)

    print(
        'Stage 6 logic: 12/12 assertions passed. '
        'No hardware commands.',
        flush=True
    )


class Drive:

    def __init__(self,host):

        self.host = host
        self.lock = threading.Lock()
        self.obs = Observation()
        self.status = 'PREVIEW - MOTORS OFF'
        self.ranges = '--'
        self.pulses = 0
        self.fault = False
        self.cancel = threading.Event()
        self.thread = None

    def update(self,observation):
        with self.lock:
            self.obs = observation

    def snapshot(self):
        with self.lock:
            return (
                self.obs,self.status,
                self.ranges,self.pulses
            )

    def report(self,status,ranges=None):

        with self.lock:
            self.status = status

            if ranges is not None:
                self.ranges = ranges

    def arm(self):

        if self.fault or (
            self.thread and self.thread.is_alive()
        ):
            return

        self.cancel.clear()

        with self.lock:
            self.pulses = 0
            self.ranges = '--'
            self.status = 'CONNECTING MOTOR LINK'

        self.thread = threading.Thread(
            target=self.run,
            name='kinetiq-drive'
        )

        self.thread.start()

    def run(self):

        from .motors import MotorLink

        link = None

        try:

            link = MotorLink(self.host)
            link.stop()

            print(
                'Initial STOP acknowledged',
                flush=True
            )

            end = time.monotonic()+SESSION_S
            seen = self.snapshot()[0].seq
            count = 0
            previous = 'STOP'

            self.report('ARMED - WAITING FOR TARGET')

            while (
                not self.cancel.is_set()
                and time.monotonic() < end
                and self.pulses < MAX_PULSES
            ):

                link.read(.03)

                o = self.snapshot()[0]

                if not valid(o,time.monotonic()):

                    count,previous = 0,'STOP'

                    self.report(
                        'HOLD - NO RELIABLE TARGET'
                    )
                    continue

                if o.seq == seen:
                    continue

                seen = o.seq

                count = (
                    count+1
                    if o.plan == previous
                    else 1
                )

                previous = o.plan

                if count < 3:
                    continue

                start = time.monotonic()

                a = link.distance()

                if self.cancel.wait(.10):
                    break

                b = link.distance()

                ranges = f'{a}/{b} cm'

                if not range_safe(a,b):

                    self.report(
                        'HOLD - RANGE BLOCKED OR UNCERTAIN',
                        ranges
                    )

                    count = 0
                    self.cancel.wait(.15)
                    continue

                until = min(
                    end,time.monotonic()+.25
                )

                current = self.snapshot()[0]

                while (
                    current.seq == o.seq
                    and time.monotonic() < until
                    and not self.cancel.is_set()
                ):

                    link.read(.02)

                    current = self.snapshot()[0]

                if (
                    self.cancel.is_set()
                    or time.monotonic() >= end
                    or time.monotonic()-start > 1.0
                    or current.seq <= o.seq
                    or not valid(
                        current,time.monotonic()
                    )
                    or current.plan != o.plan
                ):

                    count = 0
                    continue

                latest = self.snapshot()[0]
                now = time.monotonic()

                if (
                    self.cancel.is_set()
                    or now >= end
                    or now-start > 1.0
                    or not valid(latest,now)
                    or latest.plan != current.plan
                ):

                    count = 0
                    continue

                current = latest

                duration = pulse_ms(current)

                h = link.next_id()

                self.report(
                    f'MOVING {current.plan} {duration} ms',
                    ranges
                )

                if self.cancel.is_set():
                    break

                link.request({
                    'H':h,
                    'N':2,
                    'D1':DIRECTIONS[current.plan],
                    'D2':PWM,
                    'T':duration
                },rf'\{{{h}_ok\}}')

                link.stop()

                with self.lock:
                    self.pulses += 1
                    n = self.pulses

                print(
                    f'PULSE {n}: {current.plan} '
                    f'{duration} ms | range {ranges} '
                    f'| ACK + STOP OK',
                    flush=True
                )

                seen = self.snapshot()[0].seq

                count,previous = 0,'STOP'

                self.report(
                    'ARMED - RECHECKING TARGET',
                    ranges
                )

        except Exception as error:

            self.fault = True

            print(
                f'MOTOR FAULT: {error}',
                flush=True
            )

        finally:

            if link is not None:

                try:

                    link.stop()

                    print(
                        'Final STOP acknowledged',
                        flush=True
                    )

                except Exception as error:

                    self.fault = True

                    print(
                        f'Final STOP UNVERIFIED: {error}',
                        flush=True
                    )

                finally:
                    link.sock.close()

            self.report(
                'FAULT - SWITCH OFF CAR'
                if self.fault
                else 'DISARMED - STOP ACKNOWLEDGED'
            )

            print(
                f'Session finished: {self.pulses} '
                f'acknowledged pulses',
                flush=True
            )


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument('--host')
    parser.add_argument(
        '--bench',action='store_true'
    )
    parser.add_argument(
        '--self-test',action='store_true'
    )

    args = parser.parse_args()

    if args.self_test:
        self_test()
        return

    import cv2
    import numpy as np

    from .camera import CameraReader
    from .config import load_settings
    from .vision import BallDetector, annotate
    from .__main__ import decode
    from .tracking import Tracker

    s = load_settings()

    if args.host:

        s = replace(
            s,camera=replace(
                s.camera,host=args.host
            )
        )

    if args.bench:

        if input(
            'All wheels OFF floor. Type BENCH: '
        ).strip().upper() != 'BENCH':
            return

    drive = Drive(s.camera.host)

    detector = BallDetector(s.vision)
    tracker = Tracker()

    camera = CameraReader(s.camera).start()

    frame = target = None
    last = -1
    fps = 0.
    count = 0
    tick = time.monotonic()

    name = 'KINETIQ | Stage 6'

    print(
        f'Camera: {s.camera.url}\n'
        'A = arm bench | SPACE = disarm | Q = quit',
        flush=True
    )

    try:

        cv2.namedWindow(
            name,cv2.WINDOW_NORMAL
        )

        cv2.resizeWindow(name,800,600)

        while True:

            snap = camera.snapshot()
            now = time.monotonic()

            if (
                snap.status != 'CONNECTED'
                or snap.jpeg is None
                or now-snap.received_at > FRESH
            ):

                frame = target = None
                tracker.reset()

                drive.update(
                    Observation(seq=snap.sequence)
                )

            elif snap.sequence != last:

                last = snap.sequence

                frame = decode(
                    snap.jpeg,
                    s.camera.mirror_horizontal
                )

                if frame is None:

                    target = None
                    tracker.reset()

                    drive.update(
                        Observation(seq=last)
                    )

                else:

                    target,_ = detector.detect(frame)

                    count += 1

                    w = frame.shape[1]

                    tracker.update(
                        target,last,
                        time.monotonic(),w,
                        s.vision.centre_deadband
                    )

                    plan = (
                        tracker.action
                        if tracker.ready()
                        and target is not None
                        else 'STOP'
                    )

                    drive.update(
                        Observation(
                            last,
                            snap.received_at,
                            plan,
                            target.x/w
                            if target else .5,
                            target.diameter/w
                            if target else 0.
                        )
                    )

            if now-tick >= 1:

                fps,count,tick = (
                    count/(now-tick),0,now
                )

            o,status,ranges,pulses = drive.snapshot()

            plan = (
                o.plan
                if valid(o,time.monotonic())
                else 'STOP'
            )

            canvas = (
                annotate(
                    frame,target,s.vision,fps
                )
                if frame is not None
                else np.zeros((600,800,3),np.uint8)
            )

            h,w = canvas.shape[:2]

            cv2.rectangle(
                canvas,(0,h-85),(w,h),
                (20,20,20),-1
            )

            lines = (
                f'PLAN: {plan} | Lock: {tracker.count}/3'
                f' | Last range: {ranges}',
                f'{status} | {pulses}/{MAX_PULSES}',
                'A: arm bench | SPACE: disarm | Q: quit'
            )

            for i,text in enumerate(lines):

                cv2.putText(
                    canvas,text,
                    (10,h-60+25*i),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    .52,(0,255,255),1,cv2.LINE_AA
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

            if key == 32:
                drive.cancel.set()

            if args.bench and key in (
                ord('a'),ord('A')
            ):
                drive.arm()

    finally:

        drive.cancel.set()
        drive.update(Observation())

        cv2.destroyAllWindows()
        camera.stop()

        if drive.thread:
            drive.thread.join()

        print('Stage 6 closed.',flush=True)


if __name__ == '__main__':
    main()
