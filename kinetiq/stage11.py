"""KINETIQ Stage 9.0 - clearance-gated acceleration and closer approach.
Single motor socket owner; no unbounded motor commands or new firmware.
"""
import argparse
from collections import deque
from dataclasses import replace
import threading
import time

from .drive import (
    Drive, Observation, valid, range_safe, pulse_ms,
    FRESH, CLEAR_CM, MAX_PULSES, SESSION_S, PWM, DIRECTIONS,
)

SAMPLE_GAP = .07       # minimum time after a range response
RANGE_MAX_AGE = .65    # age of oldest retained sample, from request start


MAX_PULSES = 30
STOP_RATIO = .28
RESUME_RATIO = .24
TOUCH_MIN = 12
TOUCH_STEPS = 12


def valid(o, now):
    return (
        o.plan in DIRECTIONS
        and 0 <= now-o.at <= FRESH
        and 0 < o.diameter < STOP_RATIO
    )


SEARCH_STEPS = 16
SEARCH_MS = 180
SEARCH_PWM = 80
SEARCH_CLEAR_CM = 60
SEARCH_DELAY = .70
SEARCH_PLANS = ('SEARCH_LEFT','SEARCH_RIGHT')


def command_valid(o,now):
    return valid(o,now)

def search_safe(clearance,now):
    return (
        clearance.ready(now)
        and all(
            v[0] >= SEARCH_CLEAR_CM
            for v in clearance.samples
        )
    )


class SearchPolicy:

    def __init__(self):
        self.reset()

    def reset(self):
        self.seen = False
        self.direction = 'RIGHT'
        self.size = 0.
        self.missing = None
        self.previous = None
        self.frames = 0

    def observe(self,target,locked,near,width,at):

        if self.previous is not None and not (
            0 < at-self.previous <= FRESH
        ):
            self.reset()

        self.previous = at

        if target is not None:

            self.missing = None
            self.frames = 0
            self.size = target.diameter/width

            if locked and not near:

                self.seen = True

                if target.x/width < .48:
                    self.direction = 'LEFT'

                elif target.x/width > .52:
                    self.direction = 'RIGHT'

            return 'STOP'

        if near or not self.seen or self.size >= .105:
            return 'STOP'

        if self.missing is None:
            self.missing = at

        self.frames += 1

        if (
            self.frames >= 5
            and at-self.missing >= SEARCH_DELAY
        ):
            return 'SEARCH_'+self.direction

        return 'STOP'


class Clearance:

    def __init__(self):
        self.samples=deque(maxlen=2)

    def clear(self):
        self.samples.clear()

    def add(self,cm,started,completed):

        if (
            not TOUCH_MIN<=cm<150
            or completed-started>RANGE_MAX_AGE
        ):
            self.clear()
            return

        self.samples.append((cm,started,completed))

        if (
            len(self.samples)==2
            and abs(self.samples[0][0]-cm)>20
        ):
            self.samples.popleft()

    def ready(self,now,o=None):

        if len(self.samples)!=2 or not all(
            0<=now-start<=RANGE_MAX_AGE
            for _,start,_ in self.samples
        ):
            return False

        a,b=(v[0] for v in self.samples)

        if min(a,b)>=CLEAR_CM:
            return range_safe(a,b)

        return (
            o is not None
            and valid(o,now)
            and o.plan=='FORWARD'
            and abs(o.x-.5)<=.07
            and o.diameter>=.10
            and abs(a-b)<=5
            and TOUCH_MIN<=min(a,b)
            and max(a,b)<150
        )

    def text(self):

        return (
            '/'.join(str(v[0]) for v in self.samples)
            +' cm' if self.samples else '--'
        )


def creeping(o,clearance):

    return (
        o.diameter>=.10
        or any(
            v[0]<CLEAR_CM for v in clearance.samples
        )
    )

def duration_for(o,clearance):

    return 100 if creeping(o,clearance) else pulse_ms(o)


def speed_for(o,clearance):

    if creeping(o,clearance):
        return 70 if o.plan=='FORWARD' else 72

    return 80

def proximity_hold(held, diameter):
    if diameter <= 0:
        return held
    if diameter >= STOP_RATIO:
        return True
    if diameter <= RESUME_RATIO:
        return False
    return held


class ScheduledDrive(Drive):
    def __init__(self, host):
        super().__init__(host)
        self.epoch = 0

    def update(self, observation):
        # Record discontinuities even if a later frame restores lock.
        with self.lock:
            if (not command_valid(observation, time.monotonic())
                    or observation.plan != self.obs.plan):
                self.epoch += 1
            self.obs = observation

    def decision(self):
        with self.lock:
            return self.obs, self.epoch

    def run(self):
        from .motors import MotorLink
        link = None
        clearance = Clearance()
        started = time.monotonic()
        motor_ms = 0
        attempts = 0
        search_steps = 0
        touch_steps = 0
        last_logs = {}
        after_stop = started
        next_sample = started

        def hold(reason, ranges):
            self.report('HOLD - '+reason, ranges)
            now = time.monotonic()
            if now-last_logs.get(reason, -1e9) >= 2.:
                print(f'HOLD: {reason} | {ranges}', flush=True)
                last_logs[reason] = now

        try:
            link = MotorLink(self.host)
            link.stop()
            print('Initial STOP acknowledged', flush=True)
            after_stop = time.monotonic()
            end = after_stop + SESSION_S
            while (not self.cancel.is_set() and time.monotonic() < end
                   and self.pulses < MAX_PULSES and touch_steps < TOUCH_STEPS):
                # Only this thread reads/writes port 100. No overlap with pulses.
                link.read(.01)
                now = time.monotonic()
                if now >= next_sample:
                    sample_start = now
                    cm = link.distance()
                    done = time.monotonic()
                    attempts += 1
                    clearance.add(cm, sample_start, done)
                    next_sample = done + SAMPLE_GAP
                    if cm < TOUCH_MIN:
                        hold('OBSTACLE TOO CLOSE', f'{cm} cm')
                    elif cm >= 150:
                        hold('RANGE UNKNOWN', f'{cm} cm')
                    elif not clearance.ready(done,self.decision()[0]):
                        hold('COLLECTING CLEARANCE', clearance.text())
                now = time.monotonic()
                o, epoch = self.decision()
                if not command_valid(o, now) or o.at <= after_stop:
                    hold('WAITING FOR FRESH VISUAL LOCK', clearance.text())
                    self.cancel.wait(.015)
                    continue
                if not clearance.ready(now,o):
                    self.cancel.wait(.015)
                    continue
                scanning = o.plan in SEARCH_PLANS

                if scanning and (
                    search_steps >= SEARCH_STEPS
                    or not search_safe(clearance,now)
                ):
                    hold(
                        'SEARCH LIMIT'
                        if search_steps >= SEARCH_STEPS
                        else 'SEARCH BLOCKED - CLEARANCE',
                        clearance.text()
                    )
                    self.cancel.wait(.015)
                    continue

                # The UI's Tracker already requires 3 consecutive frames.
                # Do not impose a second independent three-frame lock.
                h = link.next_id()
                duration = duration_for(o, clearance)
                self.report(f'MOVING {o.plan} {duration} ms', clearance.text())
                # Revalidate immediately before sending a bounded pulse.
                latest, current_epoch = self.decision()
                now = time.monotonic()
                if (self.cancel.is_set() or now+duration/1000 >= end
                        or epoch != current_epoch or latest.plan != o.plan
                        or not command_valid(latest, now) or latest.at <= after_stop
                        or not clearance.ready(now,latest)):
                    continue
                if scanning and not search_safe(clearance,now):
                    continue

                duration = duration_for(latest, clearance)
                if now+duration/1000 >= end:
                    break
                ranges = clearance.text()
                power = speed_for(latest, clearance)

                final_step = bool(touch_steps) or (
                    latest.plan=='FORWARD'
                    and creeping(latest,clearance)
                )

                if final_step:

                    if (
                        latest.plan!='FORWARD'
                        or abs(latest.x-.5)>.07
                    ):
                        hold(
                            'TOUCH HOLD - CENTRE BALL',
                            ranges
                        )
                        self.cancel.wait(.015)
                        continue

                    if latest.diameter<.075:
                        hold(
                            'TOUCH END - BALL MOVED AWAY',
                            ranges
                        )
                        break

                    duration,power=100,70
                clearance.clear()
                # request() is blocking. An active pulse cannot be interrupted
                # by this loop; firmware T bounds motion, then explicit STOP.
                link.request({'H':h,'N':2,'D1':DIRECTIONS[latest.plan.removeprefix('SEARCH_')],
                              'D2':power,'T':duration}, rf'\{{{h}_ok\}}')
                link.stop()
                after_stop = time.monotonic()
                next_sample = after_stop
                motor_ms += duration

                if final_step:

                    touch_steps += 1

                    print(
                        f'TOUCH STEP {touch_steps}/{TOUCH_STEPS}',
                        flush=True
                    )

                if scanning:
                    search_steps += 1
                    print(
                        f'SEARCH STEP {search_steps}/{SEARCH_STEPS}',
                        flush=True
                    )
                with self.lock:
                    self.pulses += 1
                    n = self.pulses
                print(f'PULSE {n}: {latest.plan} {duration} ms | '
                      f'PWM {power} | range {ranges} | ACK + STOP OK', flush=True)
                self.report('ARMED - RECHECKING TARGET', ranges)
        except Exception as error:
            self.fault = True
            print(f'MOTOR FAULT: {error}', flush=True)
        finally:
            if link is not None:
                try:
                    link.stop()
                    print('Final STOP acknowledged', flush=True)
                except Exception as error:
                    self.fault = True
                    print(f'Final STOP UNVERIFIED: {error}', flush=True)
                finally:
                    link.sock.close()
            self.report('FAULT - SWITCH OFF CAR' if self.fault
                        else 'DISARMED - STOP ACKNOWLEDGED')
            elapsed = time.monotonic()-started
            duty = 100*motor_ms/(1000*elapsed) if elapsed else 0.
            print(f'Stage 11 summary: {self.pulses} acknowledged pulses | '
                  f'{attempts} range readings | {search_steps} search steps | {motor_ms} ms commanded | '
                  f'{elapsed:.1f} s | duty {duty:.1f}%', flush=True)


def self_test():

    from .stage10 import self_test as prior_test
    prior_test()

    r=Clearance()

    o=Observation(1,10.2,'FORWARD',.5,.15)

    r.add(27,10.,10.01)
    r.add(29,10.1,10.11)

    assert r.ready(10.2,o)
    assert not r.ready(10.2)
    assert not r.ready(10.2,replace(o,x=.65))
    assert not r.ready(10.2,replace(o,plan='LEFT'))
    assert not r.ready(10.2,replace(o,diameter=.05))
    assert not r.ready(10.2,replace(o,plan='STOP'))
    assert not r.ready(11.,o)

    assert duration_for(o,r)==100 and speed_for(o,r)==70

    r.add(11,10.21,10.22)
    assert not r.ready(10.23,o)

    r.add(150,10.24,10.25)
    assert not r.ready(10.26,o)

    r.add(20,10.27,10.28)
    r.add(30,10.3,10.31)

    assert not r.ready(10.32,o)

    assert not command_valid(
        replace(o,plan='SEARCH_LEFT',diameter=0),
        10.2
    )

    assert not valid(
        replace(o,diameter=.28),10.2
    )

    print(
        'Stage 11: 13/13 touch checks passed. No hardware commands.',
        flush=True
    )

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument('--host')
    parser.add_argument(
        '--bench',action='store_true'
    )
    parser.add_argument('--floor',action='store_true')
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
    from .vision import BallDetector, annotate as base_annotate
    from .motion_overlay import MotionOverlay
    annotate = MotionOverlay(base_annotate)
    from .__main__ import decode
    from .tracking_stage11 import Tracker

    s = load_settings()

    s = replace(
        s,vision=replace(
            s.vision,centre_deadband=.14
        )
    )

    if args.host:

        s = replace(
            s,camera=replace(
                s.camera,host=args.host
            )
        )

    if args.bench and args.floor:
        parser.error("Choose either --bench or --floor")

    if args.floor:
        if input("Clear floor, supervised, power switch accessible. Type TOUCH: ").strip().upper() != "TOUCH":
            return

    if args.bench:

        if input(
            'All wheels OFF floor. Type BENCH: '
        ).strip().upper() != 'BENCH':
            return

    drive = ScheduledDrive(s.camera.host)

    detector = BallDetector(s.vision)
    tracker = Tracker()
    search = SearchPolicy()

    camera = CameraReader(s.camera).start()

    frame = target = None
    near_hold = False
    last = -1
    fps = 0.
    count = 0
    tick = time.monotonic()

    name = 'KINETIQ | Stage 11 - TOUCH'
    mode = 'FLOOR' if args.floor else 'BENCH' if args.bench else 'PREVIEW'
    hint = f'A: arm {mode} | SPACE: disarm | Q: quit' if args.floor or args.bench else 'PREVIEW ONLY | Q: quit'

    print(
        f'Camera: {s.camera.url}\n' + hint,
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
                search.reset()
                detector.reset()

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
                    search.reset()
                    detector.reset()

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

                    near_hold = proximity_hold(
                        near_hold,
                        max(target.diameter, tracker.smooth.diameter
                            if tracker.smooth is not None else 0.)/w
                        if target else 0.
                    )

                    plan = (
                        tracker.action
                        if tracker.ready()
                        and target is not None
                        and not near_hold
                        else 'STOP'
                    )

                    search_plan = search.observe(
                        target,
                        tracker.ready(),
                        near_hold,
                        w,
                        snap.received_at
                    )

                    if args.floor and target is None:
                        plan = 'STOP'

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
                if command_valid(o,time.monotonic())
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
                f'PLAN: {"NEAR HOLD" if near_hold else plan} | Lock: {tracker.count}/3'
                f' | Last range: {ranges}',
                f'{status} | {pulses}/{MAX_PULSES}',
                hint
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

            if (args.bench or args.floor) and key in (
                ord('a'),ord('A')
            ):
                if not drive.thread or not drive.thread.is_alive():
                    search.reset()
                    drive.arm()

    finally:

        drive.cancel.set()
        drive.update(Observation())

        cv2.destroyAllWindows()
        camera.stop()

        if drive.thread:
            drive.thread.join()

        print('Stage 11 closed.',flush=True)


if __name__ == '__main__':
    main()
