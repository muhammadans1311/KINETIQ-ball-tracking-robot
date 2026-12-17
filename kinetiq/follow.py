"""KINETIQ - Supervised autonomous bench controller."""
import argparse
from dataclasses import replace
import time
import cv2
import numpy as np

from .camera import CameraReader
from .config import load_settings
from .vision import BallDetector, annotate
from .__main__ import decode
from .motors import MotorLink

FRESH_S = .35
MIN_RANGE_CM = 35
CLOSE_DIAMETER_RATIO = .125
MAX_PULSES = 4
ARM_SECONDS = 12


def decision(target, width, deadband):
    if target is None:
        return 'STOP'

    if target.diameter / width >= CLOSE_DIAMETER_RATIO:
        return 'STOP'

    action = target.direction(width, deadband)

    return 'FORWARD' if action == 'CENTRE' else action


def sample(camera, detector, settings):
    snap = camera.snapshot()

    if (
        snap.status != 'CONNECTED'
        or snap.jpeg is None
        or time.monotonic()-snap.received_at > FRESH_S
    ):
        return snap, None, None, 'STOP'

    frame = decode(
        snap.jpeg,
        settings.camera.mirror_horizontal
    )

    if frame is None:
        return snap, None, None, 'STOP'

    target, _ = detector.detect(frame)

    action = decision(
        target,
        frame.shape[1],
        settings.vision.centre_deadband
    )

    if time.monotonic()-snap.received_at > FRESH_S:
        return snap, None, None, 'STOP'

    return snap, frame, target, action


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument('--host', required=True)
    parser.add_argument('--bench', action='store_true')

    args = parser.parse_args()
    settings = load_settings()

    settings = replace(
        settings,
        camera=replace(
            settings.camera,
            host=args.host
        )
    )

    detector = BallDetector(settings.vision)

    if args.bench:
        if input(
            'Secure all wheels OFF the floor. '
            'Type BENCH to continue: '
        ) != 'BENCH':
            return

    name = 'KINETIQ | Stage 4'

    camera = CameraReader(settings.camera).start()

    link = None
    used = False
    last = -1
    stable = 0
    previous = 'STOP'
    frame = target = None
    action = 'STOP'
    pulses = 0
    end = 0.
    distance = None
    status = 'PREVIEW - MOTORS OFF'

    print('Camera:', settings.camera.url, flush=True)
    print(
        'Q = quit. A = arm once (bench mode only).',
        flush=True
    )

    try:
        cv2.namedWindow(name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(name, 800, 600)

        while True:
            snap = camera.snapshot()

            if (
                snap.status != 'CONNECTED'
                or snap.jpeg is None
                or time.monotonic()-snap.received_at > FRESH_S
            ):
                frame = target = None
                action = previous = 'STOP'
                stable = 0

            elif snap.sequence != last:

                snap, frame, target, action = sample(
                    camera, detector, settings
                )

                last = snap.sequence

                stable = (
                    stable+1
                    if action == previous and action != 'STOP'
                    else int(action != 'STOP')
                )

                previous = action

            if frame is not None:
                canvas = annotate(
                    frame, target, settings.vision
                )
            else:
                canvas = np.zeros(
                    (600,800,3), np.uint8
                )

            h,w = canvas.shape[:2]

            cv2.rectangle(
                canvas, (0,h-82), (w,h),
                (20,20,20), -1
            )

            range_text = (
                distance if distance is not None else '--'
            )

            cv2.putText(
                canvas,
                f'PLAN: {action} | stable: {stable}/3'
                f' | range: {range_text} cm',
                (10,h-56),
                cv2.FONT_HERSHEY_SIMPLEX,
                .57,(0,255,255),1
            )

            cv2.putText(
                canvas,
                f'{status} | pulses: {pulses}/{MAX_PULSES}',
                (10,h-30),
                cv2.FONT_HERSHEY_SIMPLEX,
                .55,(0,255,255),1
            )

            cv2.putText(
                canvas,
                'Q: quit | A: arm bench once',
                (10,h-9),
                cv2.FONT_HERSHEY_SIMPLEX,
                .48,(255,255,255),1
            )

            cv2.imshow(name, canvas)
            key = cv2.waitKey(15) & 255

            if (
                key in (ord('q'),ord('Q'),27)
                or cv2.getWindowProperty(
                    name,cv2.WND_PROP_VISIBLE
                ) < 1
            ):
                break

            if (
                args.bench
                and not used
                and key in (ord('a'),ord('A'))
            ):
                used = True
                link = MotorLink(args.host)
                link.stop()

                end = time.monotonic() + ARM_SECONDS
                stable = 0
                status = 'BENCH ARMED'

                print(
                    'Initial STOP acknowledged',
                    flush=True
                )

            if link is None:
                continue

            link.read(0)

            if (
                time.monotonic() >= end
                or pulses >= MAX_PULSES
            ):
                link.close()
                link = None
                status = 'BENCH COMPLETE - DISARMED'
                continue

            if action == 'STOP' or stable < 3:
                continue

            distance = link.distance()

            if not MIN_RANGE_CM <= distance <= 150:
                print(
                    'Range unsafe or invalid:',
                    distance, flush=True
                )

                link.close()
                link = None
                status = 'RANGE STOP - DISARMED'
                continue

            current, newframe, newtarget, newaction = sample(
                camera, detector, settings
            )

            if (
                newaction != action
                or newframe is None
                or time.monotonic() >= end
            ):
                stable = 0
                continue

            if time.monotonic()-current.received_at > FRESH_S:
                stable = 0
                continue

            if (
                (cv2.waitKey(1) & 255)
                in (ord('q'),ord('Q'),27)
                or cv2.getWindowProperty(
                    name,cv2.WND_PROP_VISIBLE
                ) < 1
            ):
                break

            print(
                f'PULSE {pulses+1}: {action}, '
                f'range={distance} cm',
                flush=True
            )

            link.pulse(action)
            link.stop()

            pulses += 1

            print(
                'Movement and STOP acknowledged',
                flush=True
            )

            stable = 0
            previous = 'STOP'
            last = camera.snapshot().sequence
            frame = target = None
            action = 'STOP'

    except (
        OSError, RuntimeError,
        cv2.error, ValueError, KeyboardInterrupt
    ) as error:

        print(f'BENCH EXIT: {error}', flush=True)

    finally:

        if link is not None:
            link.close()

        camera.stop()
        cv2.destroyAllWindows()

        print(
            f'Finished. Acknowledged pulses: {pulses}.',
            flush=True
        )


if __name__ == '__main__':
    main()
