"""KINETIQ - ELEGOO motor communication."""
import json
import re
import select
import socket
import time

DIRECTIONS = {
    'LEFT': 1,
    'RIGHT': 2,
    'FORWARD': 3
}

class MotorLink:
    def __init__(self, host):
        self.sock = socket.create_connection(
            (host, 100), timeout=3
        )
        self.sock.settimeout(0.15)
        self.buffer = bytearray()
        self.counter = 100

    def read(self, timeout):
        if not select.select(
            [self.sock], [], [], timeout
        )[0]:
            return []

        chunk = self.sock.recv(4096)

        if not chunk:
            raise ConnectionError('ESP32 disconnected')

        self.buffer.extend(chunk)
        replies = []

        while match := re.search(
            rb'\{[^{}]*\}', self.buffer
        ):
            message = match.group()
            del self.buffer[:match.end()]

            if message == b'{Heartbeat}':
                self.sock.sendall(b'{Heartbeat}')
            else:
                replies.append(
                    message.decode(
                        'ascii', errors='replace'
                    )
                )

        if len(self.buffer) > 4096:
            raise ConnectionError('Invalid reply stream')

        return replies

    def request(self, command, pattern):
        data = json.dumps(
            command, separators=(',', ':')
        ).encode('ascii')

        self.sock.sendall(data)
        deadline = time.monotonic() + 2.0

        while time.monotonic() < deadline:
            for reply in self.read(
                max(0, min(.1, deadline-time.monotonic()))
            ):
                if match := re.fullmatch(pattern, reply):
                    return match

        raise TimeoutError(f'No ACK: {command}')

    def next_id(self):
        self.counter += 1
        return str(self.counter)

    def stop(self):
        self.request(
            {'H':'900','N':100},
            r'\{(?:900_)?ok\}'
        )

    def distance(self):
        h = self.next_id()

        match = self.request(
            {'H':h,'N':21,'D1':2},
            rf'\{{{h}_(\d+)\}}'
        )

        return int(match.group(1))

    def pulse(self, action):
        h = self.next_id()

        self.request({
            'H':h,
            'N':2,
            'D1':DIRECTIONS[action],
            'D2':80,
            'T':400
        }, rf'\{{{h}_ok\}}')

    def close(self):
        try:
            self.stop()
            print(
                'Final STOP acknowledged',
                flush=True
            )
        except Exception as error:
            print(
                f'Final STOP unverified: {error}. '
                'SWITCH OFF CAR.',
                flush=True
            )
        finally:
            self.sock.close()
