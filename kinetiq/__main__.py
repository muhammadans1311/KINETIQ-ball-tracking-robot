"""Live, snapshot and stream-probe entry points."""
import argparse
import sys
import time
from pathlib import Path
import cv2
import numpy as np
from .camera import CameraReader
from .config import load_settings, DEFAULT_CONFIG
from .vision import BallDetector, annotate


def decode(jpeg, mirror):
    frame = cv2.imdecode(np.frombuffer(jpeg,np.uint8),cv2.IMREAD_COLOR)
    return cv2.flip(frame,1) if frame is not None and mirror else frame


def run_live(settings, seconds=None):
    detector = BallDetector(settings.vision)
    camera = CameraReader(settings.camera).start()
    name = 'KINETIQ | Vision 0.1 | Motors disabled'
    print(f'Camera: {settings.camera.url}\nQ = quit | M = mask | S = snapshot. Motors disabled.',flush=True)
    t0 = time.monotonic()
    last_id, count, fps, fps_start = -1,0,0.,t0
    frame = display = mask = None
    show_mask = False
    last_status = None
    try:
        cv2.namedWindow(name,cv2.WINDOW_NORMAL)
        cv2.resizeWindow(name,800,600)
        while seconds is None or time.monotonic()-t0 < seconds:
            now = time.monotonic()
            snap = camera.snapshot()
            fresh = snap.jpeg is not None and now-snap.received_at <= settings.camera.stale_s
            if snap.status != last_status:
                print(f'Camera: {snap.status} {snap.error}',flush=True)
                last_status = snap.status
            if fresh and snap.sequence != last_id:
                last_id = snap.sequence
                frame = decode(snap.jpeg,settings.camera.mirror_horizontal)
                if frame is not None:
                    count += 1
                    if now-fps_start >= 1:
                        fps = count/(now-fps_start)
                        fps_start,count = now,0
                    target,mask = detector.detect(frame)
                    display = annotate(frame,target,settings.vision,fps)
                else:
                    display = mask = None
            if not fresh or display is None:
                canvas = np.zeros((600,800,3),np.uint8)
                message = 'NO FRESH FRAME - STOP' if snap.status=='CONNECTED' else snap.status
                cv2.putText(canvas,message,(24,80),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,0,255),2)
                cv2.putText(canvas,'MOTORS DISABLED',(24,125),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,255,255),2)
            else:
                canvas = np.hstack((display,cv2.cvtColor(mask,cv2.COLOR_GRAY2BGR))) if show_mask and mask is not None else display
            cv2.imshow(name,canvas)
            key = cv2.waitKey(15)&255
            if key in (ord('q'),ord('Q'),27): break
            if key in (ord('m'),ord('M')): show_mask=not show_mask
            if key in (ord('s'),ord('S')) and fresh and frame is not None:
                out = Path('data')/f'frame_{time.strftime("%Y%m%d_%H%M%S")}.jpg'
                out.parent.mkdir(exist_ok=True)
                print(f'Saved {out}' if cv2.imwrite(str(out),frame) else 'Snapshot write failed',flush=True)
            if cv2.getWindowProperty(name,cv2.WND_PROP_VISIBLE)<1: break
    finally:
        camera.stop()
        cv2.destroyAllWindows()
        print('KINETIQ stopped. No motor commands were sent.',flush=True)


def probe(settings, seconds):
    camera = CameraReader(settings.camera).start()
    start = time.monotonic(); last=-1; decoded=0; shape=None; first=None; final=None
    print(f'Probing {settings.camera.url} for {seconds:g}s (no motor commands).',flush=True)
    try:
        while time.monotonic()-start<seconds:
            snap=camera.snapshot()
            if snap.jpeg is not None and snap.sequence!=last:
                last=snap.sequence
                frame=decode(snap.jpeg,False)
                if frame is not None:
                    decoded+=1; shape=frame.shape; final=time.monotonic()
                    if first is None: first=final
            time.sleep(.01)
        snap=camera.snapshot()
        fps=(decoded-1)/(final-first) if decoded>1 and final>first else 0.
        print(f'JPEGs received: {snap.sequence}\nFrames decoded by probe: {decoded}\nDecoded FPS: {fps:.2f}\nResolution: {shape[1]}x{shape[0]}' if shape else f'No decodable frames. Status: {snap.status}; error: {snap.error}')
        print(f'Reconnects: {snap.reconnects}; last status: {snap.status}')
        return 0 if decoded>=2 else 1
    finally: camera.stop()


def main(argv=None):
    parser=argparse.ArgumentParser(description='KINETIQ vision-only prototype')
    parser.add_argument('--config',type=Path,default=DEFAULT_CONFIG)
    group=parser.add_mutually_exclusive_group()
    group.add_argument('--probe',type=float,metavar='SECONDS')
    group.add_argument('--image',type=Path)
    parser.add_argument('--output',type=Path,help='Optional annotated output for --image')
    args=parser.parse_args(argv)
    try:
        settings=load_settings(args.config)
        if args.probe is not None:
            if not 0<args.probe<=300: parser.error('--probe must be 0..300 seconds')
            return probe(settings,args.probe)
        if args.image:
            frame=cv2.imread(str(args.image))
            if frame is None: raise ValueError('Unable to read image')
            if settings.camera.mirror_horizontal: frame=cv2.flip(frame,1)
            target,_=BallDetector(settings.vision).detect(frame)
            print('TARGET LOST' if target is None else f'TARGET: {target.direction(frame.shape[1],settings.vision.centre_deadband)} | centre=({target.x:.1f}, {target.y:.1f}) diameter={target.diameter:.1f}px')
            if args.output and not cv2.imwrite(str(args.output),annotate(frame,target,settings.vision)):
                raise OSError('Could not write annotated output')
            return 0 if target else 1
        run_live(settings)
        return 0
    except KeyboardInterrupt:
        return 130
    except (ValueError,OSError,TypeError,cv2.error) as error:
        print(f'KINETIQ error: {error}',file=sys.stderr)
        return 1

if __name__=='__main__':
    raise SystemExit(main())
