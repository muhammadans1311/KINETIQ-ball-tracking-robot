# KINETIQ — Autonomous Ball-Tracking Robot

A ground robot that visually detects a thrown ball, drives toward it, and docks against it — built on an ELEGOO Smart Robot Car Kit V4.0 with an ESP32 camera module added for onboard vision.

![KINETIQ HUD — locked on target](demo_screenshot_2.png)

## What it does

1. **Search** — when no ball is visible, the robot rotates in place using a direction memory (last-seen side) to re-find it.
2. **Approach** — once the camera gets a stable lock (3 consecutive confirmed frames), it drives toward the ball, correcting heading as it closes in.
3. **Close-range dock** — inside a configurable range/size threshold, it switches to a slower "creep" speed and stops at a safe standoff distance instead of ramming the target.

The whole loop runs on a live OpenCV + ultrasonic feedback pipeline, with a HUD overlay for on-the-fly debugging (seen above).

## Hardware

- ELEGOO Smart Robot Car Kit V4.0 (Arduino UNO R3, TB6612 dual motor driver)
- ESP32-WROVER camera module, streaming MJPEG over Wi-Fi
- HC-SR04 ultrasonic rangefinder for close-range safety
- Motor commands sent over a TCP socket using the ELEGOO JSON control protocol

## Software architecture

The `kinetiq/` package was built up in stages (`stage7` → `stage12`), each one adding a capability on top of the last: basic detection → tracking with smoothing → search behavior → close-approach/touch logic. `legacy_final.py` is the combined controller that merges the search stage with the close-approach stage and is what actually runs on the robot.

Key modules:
- `vision.py` / `tracking_stage12.py` — ball detection and frame-to-frame lock smoothing
- `legacy_final.py` / `stage12.py` — the main control loop: search policy, approach planning, close-range docking, motor scheduling
- `motors.py` — low-level TCP link to the ESP32/Arduino motor controller
- `camera.py` — MJPEG stream reader
- `test_turns.py` — a standalone hardware check that pulses LEFT/RIGHT/FORWARD once each, bypassing all vision code, to confirm the drivetrain itself is wired correctly

## Engineering problems found and fixed

This project went through several rounds of real-hardware testing, where behavior that looked fine in isolated unit logic broke down in practice. Each of these was root-caused from actual test footage (frame-by-frame HUD review) rather than guessed at:

| Problem | Root cause | Fix |
|---|---|---|
| Robot never searched for the ball after it was removed from view | A "last-seen ball size" flag was never cleared while the ball was missing, permanently vetoing search after any close approach | Scoped the veto to only the first few missing frames |
| Search state kept getting wiped on camera glitches | The ESP32 camera occasionally drops/corrupts a frame; the code treated that like a full disconnect and reset search memory every time | Stopped clearing search state on transient frame drops — only on a real stale/disconnected stream |
| Robot auto-disarmed mid-test | A fixed 45s session timeout was shorter than the time needed to get a lock and then test search, cutting sessions short | Extended the session window |
| Search computed correctly but motors never moved | A single pulse-count budget was shared between the approach phase, the touch phase, and search — a normal approach alone used almost the whole budget, leaving nothing for search | Gave search its own separate pulse budget, decoupled from the approach/touch budget |
| Robot froze completely near furniture, even with a solid lock on the ball | The close-range safety check only allowed movement under 40cm clearance if the planned move was "forward" — so a needed turn was blocked any time *anything* (not necessarily the ball) was within 40cm | Allowed turning in place to proceed below that clearance threshold, since pivoting doesn't close distance to a frontal obstacle the way driving forward does; forward motion keeps the strict check |

All fixes were verified against a self-test suite (`--self-test` flag) before being pushed to hardware.

## Running it

```bash
python -m kinetiq.legacy_final --floor
```

Controls: `A` to (re-)arm, `SPACE` to disarm, `Q` to quit.

## Status

Actively being tested and tuned on real hardware — search, approach, and close-range docking are all implemented and working; this repo reflects an in-progress, iteratively debugged robotics project rather than a finished product.
