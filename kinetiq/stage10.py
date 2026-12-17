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
STOP_RATIO = .15
RESUME_RATIO = .13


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
    if o.plan in SEARCH_PLANS:
        return (
            o.seq >= 0
            and 0 <= now-o.at <= FRESH
            and o.diameter == 0
        )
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
    """Two consecutive trustworthy readings; discard after every motion."""
    def __init__(self):
        self.samples = deque(maxlen=2)

    def clear(self):
        self.samples.clear()

    def add(self, cm, started, completed):
        if not CLEAR_CM <= cm < 150 or completed-started > RANGE_MAX_AGE:
            self.clear()
            return
        self.samples.append((cm, started, completed))
        if len(self.samples) == 2 and not range_safe(
            self.samples[0][0], self.samples[1][0]
        ):
            # Keep newest reading only; never authorize on disagreement.
            self.samples.popleft()

    def ready(self, now):
        return (len(self.samples) == 2
                and all(0 <= now-start <= RANGE_MAX_AGE
                        for _, start, _ in self.samples)
                and range_safe(self.samples[0][0], self.samples[1][0]))

    def text(self):
        return '/'.join(str(s[0]) for s in self.samples) + ' cm' if self.samples else '--'


def duration_for(o, clearance):
    if o.plan in SEARCH_PLANS:
        return SEARCH_MS
    # Deliberately retain validated Stage 6 PWM and pulse limits.
    if o.diameter >= .105:
        if o.plan == 'FORWARD':
            factor = max(
                0., min(
                    1., (STOP_RATIO-o.diameter)/.045
                )
            )
            return round(100+70*factor)

        return min(120,pulse_ms(o))

    return pulse_ms(o)


def pwm_for(o):
    if o.plan == 'FORWARD':
        factor = max(
            0., min(1., (.125-o.diameter)/.05)
        )
        return round(70+10*factor)

    if o.plan in ('LEFT', 'RIGHT'):
        factor = max(
            0., min(1., (abs(o.x-.5)-.10)/.20)
        )
        return round(72+8*factor)

    raise ValueError('STOP is not a movement')


def speed_for(o, clearance):
    if o.plan in SEARCH_PLANS:
        return SEARCH_PWM

    if (
        o.plan == 'FORWARD'
        and o.diameter <= .075
        and clearance.ready(time.monotonic())
        and min(
            v[0] for v in clearance.samples
        ) >= 80
    ):
        return 100

    return pwm_for(o)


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
                   and self.pulses < MAX_PULSES):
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
                    if cm < CLEAR_CM:
                        hold('OBSTACLE TOO CLOSE', f'{cm} cm')
                    elif cm >= 150:
                        hold('RANGE UNKNOWN', f'{cm} cm')
                    elif not clearance.ready(done):
                        hold('COLLECTING CLEARANCE', clearance.text())
                now = time.monotonic()
                o, epoch = self.decision()
                if not command_valid(o, now) or o.at <= after_stop:
                    hold('WAITING FOR FRESH VISUAL LOCK', clearance.text())
                    self.cancel.wait(.015)
                    continue
                if not clearance.ready(now):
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
                        or not clearance.ready(now)):
                    continue
                if scanning and not search_safe(clearance,now):
                    continue

                duration = duration_for(latest, clearance)
                if now+duration/1000 >= end:
                    break
                ranges = clearance.text()
                power = speed_for(latest, clearance)
                clearance.clear()
                # request() is blocking. An active pulse cannot be interrupted
                # by this loop; firmware T bounds motion, then explicit STOP.
                link.request({'H':h,'N':2,'D1':DIRECTIONS[latest.plan.removeprefix('SEARCH_')],
                              'D2':power,'T':duration}, rf'\{{{h}_ok\}}')
                link.stop()
                after_stop = time.monotonic()
                next_sample = after_stop
                motor_ms += duration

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
            print(f'Stage 10 summary: {self.pulses} acknowledged pulses | '
                  f'{attempts} range readings | {search_steps} search steps | {motor_ms} ms commanded | '
                  f'{elapsed:.1f} s | duty {duty:.1f}%', flush=True)


def self_test():
    from .drive import self_test as baseline_test
    baseline_test()
    r = Clearance()
    r.add(55, 10., 10.02)
    assert not r.ready(10.03)
    r.add(58, 10.14, 10.16)
    assert r.ready(10.17)
    assert not r.ready(10.66)
    r.add(35, 10.3, 10.32)
    assert not r.ready(10.33)
    r.add(55, 11., 11.02)
    assert not r.ready(11.03)
    r.add(150, 11.14, 11.16)
    assert not r.ready(11.17)
    r.add(55, 12., 12.02)
    r.add(85, 12.14, 12.16)
    assert not r.ready(12.17)
    r.add(83, 12.28, 12.30)
    assert r.ready(12.31)
    r.clear()
    assert not r.ready(12.32)
    r.add(60, 13., 13.7)
    assert not r.ready(13.71)
    o = Observation(1, 100., 'FORWARD', .5, .03)
    assert 180 <= duration_for(o, r) <= 250
    assert not valid(replace(o, at=99.), 100.)
    print('Stage 7 logic: 12/12 assertions passed. No hardware commands.', flush=True)

    assert pwm_for(o) == 80
    assert pwm_for(replace(o, diameter=.124)) == 70
    assert pwm_for(replace(o, plan='LEFT', x=.39)) == 72
    assert pwm_for(replace(o, plan='RIGHT', x=.95)) == 80

    assert proximity_hold(False,.15)
    assert proximity_hold(True,.14)
    assert proximity_hold(True,0.)
    assert not proximity_hold(True,.13)
    assert not proximity_hold(False,.14)

    print('Inherited Stage 8 checks: 9/9 passed.', flush=True)

    now = time.monotonic()
    r.clear()
    r.add(85,now-.12,now-.10)
    r.add(90,now-.02,now)

    assert speed_for(o,r) == 100
    assert speed_for(replace(o,plan='LEFT'),r) <= 80
    assert speed_for(replace(o,diameter=.10),r) <= 80

    r.clear()
    r.add(60,now-.12,now-.10)
    r.add(65,now-.02,now)

    assert speed_for(o,r) == 80

    r.add(35,now,now)

    assert speed_for(o,r) == 80 and not r.ready(now)
    assert valid(replace(o,diameter=.149),100.)
    assert not valid(replace(o,diameter=.15),100.)
    assert 100 <= duration_for(replace(o,diameter=.149),r) <= 110
    assert duration_for(replace(o,diameter=.11),r) < 180

    print('Stage 9 logic: 9/9 passed. No hardware commands.',flush=True)

    from types import SimpleNamespace

    q = SearchPolicy()
    ball = SimpleNamespace(x=100,diameter=40)

    assert q.observe(None,False,False,800,0.) == 'STOP'
    assert q.observe(ball,True,False,800,.1) == 'STOP'

    for i in range(2,10):
        q.observe(None,False,False,800,i/10)

    assert q.observe(None,False,False,800,1.) == 'SEARCH_LEFT'
    assert q.observe(ball,False,False,800,1.1) == 'STOP'
    assert q.observe(None,False,False,800,1.2) == 'STOP'
    assert q.observe(None,False,False,800,2.) == 'STOP'
    assert not q.seen

    assert command_valid(
        Observation(1,10.,'SEARCH_LEFT',.5,0.),10.1
    )

    assert not command_valid(
        Observation(1,10.,'SEARCH_LEFT',.5,0.),10.5
    )

    r.clear()
    r.add(65,10.,10.01)
    r.add(65,10.1,10.11)

    assert search_safe(r,10.12)

    r.add(59,10.2,10.21)

    assert not search_safe(r,10.22)

    print('Stage 10 search logic: 11/11 assertions passed.',flush=True)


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
    from .tracking_stage9 import Tracker

    s = load_settings()

    if args.host:

        s = replace(
            s,camera=replace(
                s.camera,host=args.host
            )
        )

    if args.bench and args.floor:
        parser.error("Choose either --bench or --floor")

    if args.floor:
        if input("Clear floor, supervised, power switch accessible. Type FLOOR: ").strip().upper() != "FLOOR":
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

    name = 'KINETIQ | Stage 10'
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
                        plan = search_plan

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

        print('Stage 10 closed.',flush=True)


if __name__ == '__main__':
    main()
