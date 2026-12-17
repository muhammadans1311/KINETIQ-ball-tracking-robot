"""KINETIQ diagnostic overlay. No motor commands."""
from collections import deque
import math
import time
import cv2


class MotionOverlay:

    def __init__(self, base):
        self.base = base
        self.points = deque(maxlen=40)
        self.last = None

    def __call__(self, frame, target, settings, fps=0.):

        canvas = self.base(frame, target, settings, fps)

        h, w = canvas.shape[:2]
        now = time.monotonic()

        if target is None:

            self.points.clear()
            self.last = None

        elif target is not self.last:

            x, y = float(target.x), float(target.y)

            if self.points:

                t, px, py = self.points[-1]

                if (
                    now-t > .35
                    or math.hypot(x-px,y-py)
                    > max(45., 2*target.radius)
                ):
                    self.points.clear()

            self.points.append((now,x,y))
            self.last = target

        while (
            self.points
            and now-self.points[0][0] > 1.5
        ):
            self.points.popleft()

        top, bottom = 70, h-85

        if bottom <= top:
            return canvas

        roi = canvas[top:bottom]

        origin = (w//2, h//2-top)
        axis = (155,155,155)

        cv2.arrowedLine(
            roi, origin,
            (origin[0]+45,origin[1]),
            axis,1,cv2.LINE_AA,tipLength=.2
        )

        cv2.arrowedLine(
            roi, origin,
            (origin[0],origin[1]+45),
            axis,1,cv2.LINE_AA,tipLength=.2
        )

        cv2.putText(
            roi,'X+',
            (origin[0]+49,origin[1]+4),
            cv2.FONT_HERSHEY_SIMPLEX,
            .4,axis,1,cv2.LINE_AA
        )

        cv2.putText(
            roi,'Y+',
            (origin[0]+4,origin[1]+48),
            cv2.FONT_HERSHEY_SIMPLEX,
            .4,axis,1,cv2.LINE_AA
        )

        if target is None or not self.points:
            return canvas

        def point(x,y):
            return (round(x),round(y)-top)

        history = list(self.points)

        for a,b in zip(history,history[1:]):

            cv2.line(
                roi,
                point(a[1],a[2]),
                point(b[1],b[2]),
                (255,220,0),2,cv2.LINE_AA
            )

        t,x,y = history[-1]
        vx = vy = 0.

        recent = [
            p for p in history
            if t-p[0] <= .35
        ]

        if len(recent)>=2:

            t0,x0,y0 = recent[0]

            if t-t0 >= .05 and now-t <= .35:

                vx = (x-x0)/(t-t0)
                vy = (y-y0)/(t-t0)

        speed = math.hypot(vx,vy)

        if speed >= 8:

            scale = min(.25,100/speed)

            cv2.arrowedLine(
                roi,
                point(x,y),
                point(x+vx*scale,y+vy*scale),
                (0,210,255),2,
                cv2.LINE_AA,tipLength=.25
            )

        label = (
            f'X:{x-w/2:+.0f} '
            f'Y:{y-h/2:+.0f} '
            f'| {speed:.0f} px/s'
        )

        cv2.putText(
            canvas,label,
            (min(290,w//3),55),
            cv2.FONT_HERSHEY_SIMPLEX,
            .5,(255,220,0),1,cv2.LINE_AA
        )

        return canvas


def main():

    from . import vision, drive

    vision.annotate = MotionOverlay(
        vision.annotate
    )

    drive.main()


if __name__ == '__main__':
    main()
