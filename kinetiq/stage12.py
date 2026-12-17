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
STOP_RATIO = .18
RESUME_RATIO = .16
TOUCH_MIN = 21
CLOSE_ENTRY = .045
TOUCH_STEPS = 16
def valid(o, now):
    return (
        o.plan in DIRECTIONS
        and 0 <= now-o.at <= FRESH
        and 0 < o.diameter < STOP_RATIO
    )


# Raised from 16 -> 60: 16 steps (2.9s motor-on) never completed a real
# rotation, so losing the ball off-frame gave up almost immediately.
# 60*180ms=10.8s matches the handover doc's own "~360 degrees or 12s max"
# target. See legacy_final.py for the matching fix plus notes on tuning
# this if your chassis turns faster/slower per step than assumed here.
SEARCH_STEPS = 60
SEARCH_MS = 180
# Raised to max (255 = full motor driver duty). Left the creep/touch speed
# (speed_for below, 70/72) alone on purpose -- that's the deliberate slow
# final approach so it doesn't ram the ball/an obstacle; everything else
# (normal approach driving + search spin) now runs at full speed.
SEARCH_PWM = 255
SEARCH_CLEAR_CM = 60
SEARCH_DELAY = .70
SEARCH_PLANS = ('SEARCH_LEFT','SEARCH_RIGHT')


def command_valid(o,now):
    # SEARCH_LEFT/SEARCH_RIGHT aren't in DIRECTIONS, so plain valid() always
    # rejected them -- search commands stalled on "WAITING FOR FRESH VISUAL
    # LOCK" forever even once plan was set to search_plan below.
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

        if near or not self.seen:
            return 'STOP'

        if self.missing is None:
            self.missing = at

        self.frames += 1

        # BUGFIX 1: self.size holds the LAST-SEEN size and is never cleared
        # while the ball is missing, so "size >= .105" used to block search
        # FOREVER after any close approach (the normal case for this robot).
        # Now the close-size veto only applies for a brief debounce window;
        # past that, a sustained loss always arms search regardless of how
        # close the ball was last seen.
        if self.size >= .105 and self.frames < 5:
            return 'STOP'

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

        # BUGFIX: this used to require o.plan == 'FORWARD' here, so ANY
        # turn (LEFT/RIGHT/SEARCH) was flatly blocked whenever the
        # ultrasonic read under CLEAR_CM on ANY side -- a doorframe or
        # furniture beside the robot (nothing to do with the ball) could
        # permanently freeze it mid-turn, even with a solid 3/3 lock on a
        # ball that was never actually close. Turning in place doesn't
        # close distance to a frontal obstacle the way FORWARD does, so
        # allow it through as long as we're still above the hard safety
        # floor (TOUCH_MIN); only FORWARD still needs the strict
        # already-centered-and-close check below.
        if (
            o is not None
            and valid(o,now)
            and (o.plan in ('LEFT','RIGHT') or o.plan in SEARCH_PLANS)
            and TOUCH_MIN<=min(a,b)
        ):
            return True

        return (
            o is not None
            and valid(o,now)
            and o.plan=='FORWARD'
            and abs(o.x-.5)<=.07
            and o.diameter >= CLOSE_ENTRY and abs(a-b) <= 5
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

    if o.plan in SEARCH_PLANS:
        return SEARCH_MS

    return 100 if creeping(o,clearance) else pulse_ms(o)


def speed_for(o,clearance):

    if o.plan in SEARCH_PLANS:
        return SEARCH_PWM

    if creeping(o,clearance):
        return 70 if o.plan=='FORWARD' else 72

    return 255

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
            # BUGFIX: self.pulses is shared by approach pulses, touch steps
            # AND search steps, all gated on the same MAX_PULSES=30. A
            # normal approach alone burns 20-27 of those, so search (meant
            # to get its own SEARCH_STEPS=60 budget) was silently starved
            # before it could ever move -- it would compute SEARCH_LEFT/
            # RIGHT correctly but the session was already out of budget.
            # Let the loop keep running on search's own budget once the
            # approach budget is spent; the explicit guard below still
            # blocks non-search pulses past MAX_PULSES.
            while (not self.cancel.is_set() and time.monotonic() < end
                   and (self.pulses < MAX_PULSES or search_steps < SEARCH_STEPS)
                   and touch_steps < TOUCH_STEPS):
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
                        if touch_steps and 0 < cm < TOUCH_MIN:
                            print("CLOSE LIMIT REACHED - DISARM", flush=True)
                            break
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
                    hold('CLOSE HOLD - RANGE OR ALIGNMENT', clearance.text())
                    self.cancel.wait(.015)
                    continue
                scanning = o.plan in SEARCH_PLANS

                # Approach/touch pulses still hard-capped at MAX_PULSES even
                # though the loop itself now keeps running past that point
                # for search's own budget.
                if not scanning and self.pulses >= MAX_PULSES:
                    hold('APPROACH PULSE LIMIT', clearance.text())
                    self.cancel.wait(.015)
                    continue

                if scanning and (
                    touch_steps
                    or search_steps >= SEARCH_STEPS
                    or not search_safe(clearance,now)
                ):
                    hold(
                        'SEARCH DISABLED AFTER CLOSE'
                        if touch_steps
                        else 'SEARCH LIMIT'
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
                            'CLOSE HOLD - CENTRE BALL',
                            ranges
                        )
                        self.cancel.wait(.015)
                        continue

                    if latest.diameter < CLOSE_ENTRY:
                        hold(
                            'CLOSE END - BALL MOVED AWAY',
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
                        f'CLOSE STEP {touch_steps}/{TOUCH_STEPS}',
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
            print(f'Stage 12 summary: {self.pulses} acknowledged pulses | '
                  f'{attempts} range readings | {search_steps} search steps | {motor_ms} ms commanded | '
                  f'{elapsed:.1f} s | duty {duty:.1f}%', flush=True)


def self_test():

    from .stage11 import self_test as prior_test
    prior_test()

    r = Clearance()

    o = Observation(1,10.2,'FORWARD',.5,.052)

    r.add(37,10.,10.01)
    r.add(38,10.1,10.11)

    assert r.ready(10.2,o)
    assert not r.ready(10.2,replace(o,diameter=.04))
    assert not r.ready(10.2,replace(o,x=.60))
    assert r.ready(10.2,replace(o,plan='LEFT'))
    assert r.ready(10.2,replace(o,plan='RIGHT'))
    assert not r.ready(11.,o)

    assert duration_for(o,r)==100 and speed_for(o,r)==70

    r.add(20,10.21,10.22)
    assert not r.ready(10.23,o)

    r.add(150,10.24,10.25)
    assert not r.ready(10.26,o)

    r.add(25,10.27,10.28)
    r.add(35,10.3,10.31)

    assert not r.ready(10.32,o)

    assert not valid(replace(o,diameter=.18),10.2)

    assert proximity_hold(False,.18)
    assert proximity_hold(True,.17)
    assert not proximity_hold(True,.16)

    print(
        'Stage 12 close approach: 13/13 checks passed.',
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
    from .tracking_stage12 import Tracker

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

    # AUTO-ARM: confirmation prompts removed per request -- --floor/--bench
    # now run straight through with no typed confirmation.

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

    name = 'KINETIQ | Stage 12 - CLOSE'
    mode = 'FLOOR' if args.floor else 'BENCH' if args.bench else 'PREVIEW'
    hint = f'AUTO-ARMED {mode} | A: re-arm | SPACE: disarm | Q: quit' if args.floor or args.bench else 'PREVIEW ONLY | Q: quit'

    print(
        f'Camera: {s.camera.url}\n' + hint,
        flush=True
    )

    try:

        cv2.namedWindow(
            name,cv2.WINDOW_NORMAL
        )

        cv2.resizeWindow(name,800,600)

        # AUTO-ARM: no more pressing A to start -- arms itself as soon as
        # the window is up, for --floor/--bench. A still re-arms manually
        # after a disarm/finish; SPACE still disarms; Q still quits.
        if args.floor or args.bench:
            search.reset()
            drive.arm()

        while True:

            snap = camera.snapshot()
            now = time.monotonic()

            if (
                snap.status != 'CONNECTED'
                or snap.jpeg is None
                or now-snap.received_at > FRESH
            ):

                # BUGFIX 2: this branch fires on every transient stale/
                # corrupt frame (this camera's "Corrupt JPEG data" glitches
                # included), which used to call search.reset() each time --
                # wiping SearchPolicy.seen/direction right when the ball
                # goes missing and search is supposed to arm. A single
                # dropped frame is not a real disconnect, so leave search's
                # own internal staleness check (inside observe(), same
                # FRESH window) to decide that instead. tracker/detector
                # still reset here since following needs frame-to-frame
                # continuity that search does not.
                frame = target = None
                tracker.reset()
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
                        # Was hardcoded to 'STOP' -- search_plan was computed
                        # above and then thrown away, so losing the ball off
                        # camera never actually triggered a search spin.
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

        print('Stage 12 closed.',flush=True)


if __name__ == '__main__':
    main()
