"""Exercise the public C++ HandDevice over a private Linux pseudo-terminal."""

import errno
import os
import pty
import select
import struct
import subprocess
import sys
import time


def crc(data):
    result = 65535
    for byte in data:
        result ^= byte
        for _ in range(8):
            result = (result >> 1) ^ (0xA001 if result & 1 else 0)
    return struct.pack("<H", result)


def registers(values):
    return struct.pack(">" + "H" * len(values), *values)


master, slave = pty.openpty()
port = os.ttyname(slave)
os.close(slave)
proc = subprocess.Popen([sys.argv[1], port])
deadline = time.monotonic() + 15
wire = bytearray()
angles = [12, 34, 56, 78, 90, 120]
seen = []
selector = 0
try:
    while proc.poll() is None:
        if time.monotonic() >= deadline:
            raise TimeoutError("virtual serial test did not finish")
        if not select.select([master], [], [], 0.02)[0]:
            continue
        try:
            wire.extend(os.read(master, 4096))
        except OSError as exc:
            if exc.errno != errno.EIO:
                raise
            time.sleep(0.005)
            continue
        while len(wire) >= 8:
            unit, fc, start, count = struct.unpack(">BBHH", wire[:6])
            length = 9 + wire[6] if fc == 16 else 8
            if len(wire) < length:
                break
            request = bytes(wire[:length])
            del wire[:length]
            assert crc(request[:-2]) == request[-2:], request.hex()
            seen.append((unit, fc, start, count))
            if unit != 247:
                continue
            if fc in (3, 4):
                values = {
                    154: [6, 4, 1, 2, 3, 76, 1, 2, 3, 15],
                    0: angles,
                    12: [42, 43, 44, 45, 46, 47],
                    24: [256, 0, 0, 0, 0, 0],
                    30: [80, 81, 82, 83, 84, 85] if fc == 3 else None,
                    56: [selector, 0xC6] + [selector] * 72,
                }.get(start)
                if values is None:
                    reply = bytes((unit, fc | 128, 2))
                else:
                    assert len(values) == count
                    reply = bytes((unit, fc, 2 * count)) + registers(values)
            elif fc == 16:
                assert start == 0 and count == 6
                angles[:] = struct.unpack(">6H", request[7:-2])
                if angles[0] == 98:
                    continue  # The device applied the write, but its ACK was lost.
                reply = request[:6]
            else:
                assert fc == 6 and start == 36
                selector = count
                reply = request[:6]
            os.write(master, reply + crc(reply))
    if rc := proc.wait():
        sys.exit(rc)
    assert seen[:6] == [
        (unit, 4, address, count)
        for unit in (1, 247)
        for address, count in ((30, 15), (154, 10), (200, 23))
    ], seen
    assert sum(fc == 16 for _, fc, _, _ in seen) == 2, seen
    print(f"Virtual Modbus exchanges: {len(seen)}; no position writes were replayed")
finally:
    if proc.poll() is None:
        proc.terminate()
        proc.wait(timeout=3)
    os.close(master)
