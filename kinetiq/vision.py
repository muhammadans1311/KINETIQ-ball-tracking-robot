"""KINETIQ V5 - Hybrid visual tracking."""
import math
import time
import cv2
import numpy as np

from .vision_v4 import (
    Target,
    BallDetector as GlobalDetector,
    annotate as old_annotate
)

HOLD = .45
LOCAL_LIMIT = 1.2

_display = ('LOST', 0.)


class BallDetector:

    def __init__(self, config):

        self.global_detector = GlobalDetector(config)

        self.kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (3,3)
        )

        self.reset()

    def reset(self):

        self.target = self.gray = self.model = None
        self.seen = self.global_seen = 0.

    def predict(self, gray):

        t = self.target

        if (
            self.gray is None
            or self.gray.shape != gray.shape
        ):
            return t.x, t.y

        points = np.float32(
            [[t.x, t.y]] + [
                [
                    t.x+t.radius*k*math.cos(a),
                    t.y+t.radius*k*math.sin(a)
                ]
                for k in (.55,.9)
                for a in np.linspace(
                    0,2*math.pi,12,endpoint=False
                )
            ]
        ).reshape(-1,1,2)

        params = dict(
            winSize=(21,21),
            maxLevel=2,
            criteria=(
                cv2.TERM_CRITERIA_EPS
                | cv2.TERM_CRITERIA_COUNT,
                20,.03
            )
        )

        try:

            q,s,_ = cv2.calcOpticalFlowPyrLK(
                self.gray,gray,points,None,**params
            )

            if q is None or s is None:
                return t.x,t.y

            back,b,_ = cv2.calcOpticalFlowPyrLK(
                gray,self.gray,q,None,**params
            )

            if back is None or b is None:
                return t.x,t.y

            good = (
                (s.ravel()==1)
                & (b.ravel()==1)
                & (
                    np.linalg.norm(
                        back-points,axis=2
                    ).ravel()<1.5
                )
            )

            offsets = (
                q-points
            ).reshape(-1,2)[good]

            if len(offsets)>=5:

                dx,dy = np.median(offsets,axis=0)

                if math.hypot(dx,dy)<=max(
                    40,2*t.radius
                ):
                    return (
                        t.x+float(dx),
                        t.y+float(dy)
                    )

        except cv2.error:
            pass

        return t.x,t.y

    @staticmethod
    def evidence(lab,hsv,x,y,r):

        H,W = lab.shape[:2]

        x0,x1 = (
            max(0,int(x-2*r)),
            min(W,int(x+2*r)+1)
        )

        y0,y1 = (
            max(0,int(y-2*r)),
            min(H,int(y+2*r)+1)
        )

        yy,xx = np.ogrid[y0:y1,x0:x1]

        d = (xx-x)**2+(yy-y)**2

        core = d<=(.7*r)**2

        ring = (
            (d>=(1.2*r)**2)
            & (d<=(1.9*r)**2)
        )

        if core.sum()<8 or ring.sum()<12:
            return None

        l = lab[y0:y1,x0:x1].astype(np.float32)
        h = hsv[y0:y1,x0:x1].astype(np.float32)

        c = np.median(l[core],axis=0)
        bg = np.median(l[ring],axis=0)

        sd = float(
            np.median(h[:,:,1][core])
            - np.median(h[:,:,1][ring])
        )

        return (
            c,
            float(c[2]-bg[2]),
            float(bg[1]-c[1]),
            sd
        )

    def local(self,lab,hsv,px,py):

        t = self.target

        H,W = lab.shape[:2]

        span = max(36,2.6*t.radius)

        x0,x1 = (
            max(0,int(px-span)),
            min(W,int(px+span)+1)
        )

        y0,y1 = (
            max(0,int(py-span)),
            min(H,int(py+span)+1)
        )

        if x1<=x0 or y1<=y0:
            return None

        l = lab[y0:y1,x0:x1].astype(np.float32)
        h = hsv[y0:y1,x0:x1]

        a,b = l[:,:,1],l[:,:,2]

        m = self.model

        mask = (
            (h[:,:,0]>=17)
            & (h[:,:,0]<=55)
            & (h[:,:,1]>=20)
            & (h[:,:,2]>=70)
            & (a<=131)
            & (b>=136)
            & (abs(a-m[1])<=13)
            & (abs(b-m[2])<=24)
        ).astype(np.uint8)*255

        mask = cv2.morphologyEx(
            mask,cv2.MORPH_OPEN,self.kernel
        )

        mask = cv2.morphologyEx(
            mask,cv2.MORPH_CLOSE,self.kernel
        )

        contours,_ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        found = []

        for c in contours:

            area = cv2.contourArea(c)
            p = cv2.arcLength(c,True)

            if area<25 or p<=0:
                continue

            (x,y),r = cv2.minEnclosingCircle(c)

            if not max(
                3,.65*t.radius
            )<=r<=1.55*t.radius:
                continue

            if (
                x-r<1 or y-r<1
                or x+r>=x1-x0-1
                or y+r>=y1-y0-1
            ):
                continue

            circ = 4*math.pi*area/p**2
            fill = area/(math.pi*r*r)

            if circ<.50 or fill<.55:
                continue

            x += x0
            y += y0

            dist = math.hypot(x-px,y-py)

            if dist>max(23,1.3*t.radius):
                continue

            e = self.evidence(lab,hsv,x,y,r)

            if e is None:
                continue

            color,bd,ad,sd = e

            if bd<7 or (ad<2 and sd<8):
                continue

            if (
                abs(color[1]-m[1])>13
                or abs(color[2]-m[2])>24
            ):
                continue

            score = (
                bd+max(0,ad)
                +12*circ
                +10*fill
                -.4*dist
            )

            found.append(
                (score,Target(x,y,r,area,circ))
            )

        found.sort(
            key=lambda v:v[0],
            reverse=True
        )

        if not found or (
            len(found)>1
            and found[0][0]-found[1][0]<6
        ):
            return None

        return found[0][1]

    def detect(self,frame):

        global _display

        now = time.monotonic()

        gray = cv2.cvtColor(
            frame,cv2.COLOR_BGR2GRAY
        )

        lab = cv2.cvtColor(
            frame,cv2.COLOR_BGR2LAB
        )

        hsv = cv2.cvtColor(
            frame,cv2.COLOR_BGR2HSV
        )

        if self.target is not None and (
            now-self.seen>HOLD
            or self.gray.shape!=gray.shape
        ):
            self.reset()

        target,mask = self.global_detector.detect(
            frame
        )

        mode = 'DETECTED'

        if self.target is not None:

            px,py = self.predict(gray)

            t = self.target

            if target is not None and (
                math.hypot(
                    target.x-px,target.y-py
                )>max(28,1.5*t.radius)
                or not .55<=target.radius/t.radius<=1.8
            ):
                target = None

            if (
                target is None
                and now-self.global_seen<=LOCAL_LIMIT
            ):

                target = self.local(
                    lab,hsv,px,py
                )

                mode = 'LOCAL VERIFIED'

        if target is None:

            _display = (
                'REACQUIRING'
                if self.target is not None
                else 'LOST',
                now
            )

            return None,mask

        e = self.evidence(
            lab,hsv,
            target.x,target.y,target.radius
        )

        if e is None:

            _display = (
                'REACQUIRING'
                if self.target is not None
                else 'LOST',
                now
            )

            return None,mask

        color = e[0]

        if self.model is None:

            self.model = color.copy()

        elif mode=='DETECTED':

            self.model = (
                .8*self.model+.2*color
            )

        if mode=='DETECTED':
            self.global_seen = now

        self.target = target
        self.gray = gray
        self.seen = now

        _display = (mode,now)

        return target,mask


def annotate(frame,target,settings,fps=0.):

    canvas = old_annotate(
        frame,target,settings,fps
    )

    mode,at = _display

    if (
        target is None
        and mode=='REACQUIRING'
        and time.monotonic()-at<=HOLD
    ):

        cv2.rectangle(
            canvas,(0,0),
            (canvas.shape[1],35),
            (25,25,25),-1
        )

        cv2.putText(
            canvas,
            'REACQUIRING - STOP',
            (12,27),
            cv2.FONT_HERSHEY_SIMPLEX,
            .65,(0,190,255),2,cv2.LINE_AA
        )

    elif (
        target is not None
        and mode=='LOCAL VERIFIED'
    ):

        cv2.rectangle(
            canvas,(0,0),
            (canvas.shape[1],35),
            (25,25,25),-1
        )

        text = (
            f'LOCAL VERIFIED: '
            f'{target.direction(frame.shape[1],settings.centre_deadband)}'
            f' | {target.diameter:.0f}px'
        )

        cv2.putText(
            canvas,text,(12,27),
            cv2.FONT_HERSHEY_SIMPLEX,
            .65,(0,255,0),2,cv2.LINE_AA
        )

    return canvas
