"""Standalone hardware test: confirms LEFT/RIGHT/FORWARD each actually
turn the correct way, with NO camera/vision involved at all.

Run from D:\\KINETIQ_v0.1.0\\KINETIQ with:
    .\\.venv\\Scripts\\python.exe test_turns.py

This bypasses tracking_stage12, stage12.py, SearchPolicy -- everything.
It only uses kinetiq/motors.py's MotorLink.pulse(), which sends one raw
400ms PWM-80 command directly to the UNO and waits for the real ACK.
If a run's wheels don't move the way its label says, it's a wiring /
motor-driver / DIRECTIONS-mapping issue, not a vision or search bug --
and this isolates that from everything we've been testing in stage12.
"""
from kinetiq.config import load_settings
from kinetiq.motors import MotorLink

def main():
    host = load_settings().camera.host

    # BUGFIX: the original version held ONE connection open across all the
    # input() waits. The ESP32 drops an idle TCP socket after a few seconds,
    # so by the time you finished reading/typing between prompts, the next
    # pulse failed with "ESP32 disconnected" -- nothing to do with LEFT/
    # RIGHT/FORWARD themselves. Now it opens a fresh connection right
    # before each pulse, so there's no idle gap for the board to time out.
    if input('Clear floor, supervised. Type GO to run LEFT/RIGHT/FORWARD one at a time: ').strip().upper() != 'GO':
        return

    for action in ('LEFT', 'RIGHT', 'FORWARD'):
        input(f'\nPress Enter to pulse {action} (400ms, PWM 80) ...')
        print(f'Connecting to {host} ...')
        link = MotorLink(host)
        try:
            link.stop()
            link.pulse(action)
            print(f'{action}: command sent and ACKed. Which way did the wheels actually turn?')
            link.stop()
        finally:
            link.close()

if __name__ == '__main__':
    main()
