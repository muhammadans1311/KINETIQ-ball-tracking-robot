"""KINETIQ V4: Dual-mask colour recognition."""
from dataclasses import dataclass
import math
import cv2
import numpy as np


@dataclass(frozen=True)
class Target:
    x: float
    y: float
    radius: float
    area: float
    circularity: float

    @property
    def diameter(self):
        return 2*self.radius

    def direction(self,width,deadband):
        if self.x < width*(.5-deadband/2):
            return 'LEFT'
        if self.x > width*(.5+deadband/2):
            return 'RIGHT'
        return 'CENTRE'


class BallDetector:

    def __init__(self,config):

        self.config = config

        self.lower = np.array(
            config.hsv_lower,np.uint8
        )

        self.upper = np.array(
            config.hsv_upper,np.uint8
        )

        self.kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE,(3,3)
        )

    def candidates(self,mask,hsv,lab,relaxed):

        cfg = self.config
        height,width = mask.shape

        mask = cv2.morphologyEx(
            mask,cv2.MORPH_OPEN,self.kernel
        )

        mask = cv2.morphologyEx(
            mask,cv2.MORPH_CLOSE,self.kernel
        )

        contours,_ = cv2.findContours(
            mask,cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        found = []

        for c in contours:

            area = cv2.contourArea(c)

            if area < cfg.min_area_px:
                continue

            p = cv2.arcLength(c,True)

            if p <= 0:
                continue

            (x,y),r = cv2.minEnclosingCircle(c)

            if (
                r < 3
                or x-r < 2
                or x+r > width-2
                or y-r < 2
                or y+r > height-2
            ):
                continue

            circ = 4*math.pi*area/p**2
            fill = area/(math.pi*r*r)

            _,_,w,h = cv2.boundingRect(c)

            min_circ = (
                min(cfg.min_circularity,.38)
                if r > 35 and fill > .75
                else cfg.min_circularity
            )

            if (
                circ < min_circ
                or fill < .52
                or not cfg.min_aspect
                <= w/max(h,1) <= cfg.max_aspect
            ):
                continue

            # Allow distant balls with stronger visual evidence.
            far_upper = 2*r < 30 and y < .42*height

            if far_upper and (
                y < .15*height
                or 2*r < 10
                or circ < .70
                or fill < .65
            ):
                continue

            x0,x1 = (
                max(0,int(x-2*r)),
                min(width,int(x+2*r)+1)
            )

            y0,y1 = (
                max(0,int(y-2*r)),
                min(height,int(y+2*r)+1)
            )

            yy,xx = np.ogrid[y0:y1,x0:x1]

            d = (xx-x)**2+(yy-y)**2

            core = d <= (.7*r)**2

            ring = (
                (d >= (1.2*r)**2)
                & (d <= (1.9*r)**2)
            )

            if core.sum()<8 or ring.sum()<12:
                continue

            hp = hsv[y0:y1,x0:x1].astype(np.float32)
            lp = lab[y0:y1,x0:x1].astype(np.float32)

            sd = float(
                np.median(hp[:,:,1][core])
                - np.median(hp[:,:,1][ring])
            )

            bd = float(
                np.median(lp[:,:,2][core])
                - np.median(lp[:,:,2][ring])
            )

            ad = float(
                np.median(lp[:,:,1][ring])
                - np.median(lp[:,:,1][core])
            )

            brightness = float(
                np.median(hp[:,:,2][core])
            )

            # Reject weak or ambiguous distant objects.
            if far_upper and (
                bd < 16
                or sd < 20
                or ad < 4
                or brightness < 125
            ):
                continue

            if relaxed:

                if (
                    bd < (10 if r < 15 else 7)
                    or (sd < 10 and ad < 2)
                ):
                    continue

                if r < 15 and brightness < 125:
                    continue

            elif (
                bd < 9
                or (sd < 12 and ad < 4)
                or (r < 15 and brightness < 125)
            ):
                continue

            score = (
                min(sd,100)*.3
                + min(bd,60)*1.5
                + min(ad,30)*.6
                + 24*circ
                + 20*fill
                + min(2*r,40)*.2
            )

            found.append((
                score,
                Target(x,y,r,area,circ)
            ))

        return found,mask

    def detect(self,frame):

        hsv = cv2.cvtColor(
            frame,cv2.COLOR_BGR2HSV
        )

        lab = cv2.cvtColor(
            frame,cv2.COLOR_BGR2LAB
        )

        # Normal colour detection.
        strict = (
            cv2.inRange(hsv,self.lower,self.upper)
            & cv2.inRange(
                lab,(0,0,146),(255,129,255)
            )
        )

        found,mask = self.candidates(
            strict,hsv,lab,False
        )

        # Fallback for washed-out yellow balls.
        if not found:

            pale = (
                cv2.inRange(
                    hsv,(19,25,75),(55,255,255)
                )
                & cv2.inRange(
                    lab,(0,0,137),(255,126,255)
                )
            )

            found,mask = self.candidates(
                pale,hsv,lab,True
            )

        found.sort(
            key=lambda t:t[0],reverse=True
        )

        # Reject ambiguous detections.
        if not found or (
            len(found)>1
            and found[0][0]-found[1][0]<8
        ):
            return None,mask

        return found[0][1],mask


def annotate(frame,target,settings,fps=0.):

    display = frame.copy()

    h,w = display.shape[:2]

    for x in (
        int(w*(.5-settings.centre_deadband/2)),
        int(w*(.5+settings.centre_deadband/2))
    ):
        cv2.line(
            display,(x,0),(x,h-1),
            (235,235,235),1
        )

    status = 'TARGET LOST - STOP'
    colour = (0,0,255)

    if target is not None:

        centre = (
            round(target.x),round(target.y)
        )

        cv2.circle(
            display,centre,
            round(target.radius),(0,255,0),2
        )

        cv2.circle(
            display,centre,3,(0,0,255),-1
        )

        status = (
            f'TARGET: '
            f'{target.direction(w,settings.centre_deadband)}'
            f' | Diameter: {target.diameter:.0f}px'
        )

        colour = (0,255,0)

    cv2.rectangle(
        display,(0,0),(w,70),(25,25,25),-1
    )

    cv2.putText(
        display,status,(12,27),
        cv2.FONT_HERSHEY_SIMPLEX,
        .65,colour,2,cv2.LINE_AA
    )

    cv2.putText(
        display,f'FPS: {fps:.1f} | {w}x{h}',
        (12,55),cv2.FONT_HERSHEY_SIMPLEX,
        .55,(0,255,255),1,cv2.LINE_AA
    )

    cv2.putText(
        display,'MOTORS DISABLED',(12,h-14),
        cv2.FONT_HERSHEY_SIMPLEX,
        .55,(0,255,255),2,cv2.LINE_AA
    )

    return display
