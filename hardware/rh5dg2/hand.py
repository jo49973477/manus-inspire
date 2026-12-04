"""RH5DG2 V1.4 RS485, angles in tenths of mechanical degrees."""
import math
import struct
import time

import serial

# Table 35 wire order, operational endpoints, open and closed respectively.
AXES = (
    ("right_pinky_mcp_joint", 1650, 900),
    ("right_ring_mcp_joint", 1650, 900),
    ("right_middle_pitch_joint", 1650, 900),
    ("right_middle_mcp_joint", -150, 150),
    ("right_index_pitch_joint", 1650, 900),
    ("right_index_mcp_joint", -150, 150),
    ("right_pinky_pip_joint", 1900, 1050),
    ("right_ring_pip_joint", 1900, 1050),
    ("right_middle_pip_joint", 1900, 1050),
    ("right_index_pip_joint", 1900, 1050),
    ("right_thumb_yaw_joint", 1750, 650),
    ("right_thumb_mcp_joint", 1600, 1250),
    ("right_thumb_dip_joint", 2040, 1500),
)
INDEX = 4
TARGET, ACTUAL = 1080, 1136


def bound(i, raw):
    a, b = sorted(AXES[i][1:])
    return max(a, min(b, round(raw)))


class Hand:
    def __init__(self, port):
        self.bus = serial.Serial(port, 115200, timeout=.008, write_timeout=.12, exclusive=True)
        self.bus.reset_input_buffer()

    def close(self):
        self.bus.close()

    def exchange(self, op, address, data, count):
        body = struct.pack("<BBBH", 1, len(data) + 3, op, address) + data
        request = b'\xeb\x90' + body + bytes([sum(body) & 255])
        expected = b'\x90\xeb' + struct.pack("<BBBH", 1, count + 3, op, address)
        self.bus.write(request)
        until = time.monotonic() + .18
        buffer = bytearray()
        while time.monotonic() < until:
            buffer.extend(self.bus.read(max(1, self.bus.in_waiting)))
            pos = buffer.find(expected)
            if pos >= 0 and len(buffer) >= pos + 8 + count:
                frame = buffer[pos:pos + 8 + count]
                if sum(frame[2:-1]) & 255 != frame[-1]:
                    raise IOError(f"checksum address={address}, rx={frame.hex()}")
                return bytes(frame[7:-1])
        raise TimeoutError(f"address={address}, tx={request.hex()}, rx={buffer.hex()}")

    def read(self, address):
        return struct.unpack('<h', self.exchange(0x11, address, b'\x02', 2))[0]

    def angles(self):
        return [self.read(ACTUAL + i) for i in range(len(AXES))]

    def command(self, i, raw):
        return self.command_group(i, [raw])

    def command_group(self, first, values):
        if not values or not 0 <= first <= first + len(values) - 1 < len(AXES):
            raise ValueError("invalid angle channel")
        for i, raw in enumerate(values, first):
            if raw == -1 or raw != bound(i, raw):
                raise ValueError(f"invalid angle target ch={i} raw={raw}")
        addr = TARGET + first
        payload = struct.pack('<' + 'h' * len(values), *values)
        ack = self.exchange(0x12, addr, payload, 1)[0]
        if ack != 1:
            # This firmware also returns a byte-count ACK for a single word.
            # Treat it as applied only after matching a separate target read.
            if len(values) == 1 and ack == 2 and self.read(addr) == values[0]:
                return ack
            raise IOError(f"unexpected ACK={ack} address={addr}; inspect readback before retry")
        return ack


def nudge(hand, emit):
    before = hand.angles()
    current = before[INDEX]
    step = 20 if current < 1300 else -20
    target = bound(INDEX, current + step)
    if not 1 <= abs(target - current) <= 20:
        raise ValueError(f"no legal 2-degree step from {current/10} deg")
    emit(before_deg=[v/10 for v in before], old_index_target_deg=hand.read(TARGET+INDEX)/10,
         planned_index_deg=target/10)
    error = hand.read(1178+INDEX)
    if error:
        raise RuntimeError(f"index motor error={error}")
    try:
        ack = hand.command(INDEX, target)
    except (OSError, TimeoutError) as exc:
        emit(write_error=str(exc), commanded_deg=target/10)
        raise
    finally:
        # A write may have reached the hand even if the reply was lost.
        time.sleep(.4)
        after = hand.angles()
        emit(after_deg=[v/10 for v in after], target_readback_deg=hand.read(TARGET+INDEX)/10,
             index_delta_deg=(after[INDEX]-current)/10,
             other_max_delta_deg=max(abs(a-b) for i,(a,b) in enumerate(zip(after,before)) if i!=INDEX)/10)
    emit(ack=ack, commanded_deg=target/10)
    return abs(after[INDEX] - target) <= 8 and (after[INDEX]-current)*step > 0
