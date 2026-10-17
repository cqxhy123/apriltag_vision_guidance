"""Read-only decoder for the project's complete visual data packet.

Usage: python scripts/decode_vision.py capture.bin
       python scripts/decode_vision.py --hex capture_hex.txt
No serial port is opened and no data is transmitted.
"""
import argparse
import binascii
import json
from pathlib import Path
import struct

FRAME_LEN = 80
HEADER = bytes.fromhex('AA 55 07 4A')
STATUS_NAMES = {
    0: 'position_valid', 1: 'attitude_valid', 2: 'velocity_valid', 3: 'predicted',
    8: 'command_valid', 11: 'temporal_reset', 12: 'video', 13: 'status_only', 15: 'sample_time_valid',
}

def decode_frame(frame):
    """Validate one complete frame; return fields without deciding data adoption."""
    if len(frame) != FRAME_LEN or frame[:4] != HEADER:
        raise ValueError('Unexpected visual packet header or length')
    if binascii.crc_hqx(frame[2:78], 0xFFFF) != struct.unpack_from('<H', frame, 78)[0]:
        raise ValueError('CRC mismatch')
    def read(fmt, offset):
        result = struct.unpack_from('<' + fmt, frame, offset)
        return result[0] if len(result) == 1 else list(result)
    status = read('H', 26)
    age, rpe = read('H', 22), read('H', 76)
    clock = 'unknown' if not status & (1 << 15) else ('video_pts' if status & (1 << 12) else 'pc_receive_monotonic')
    return {
        'session': read('Q', 4), 'seq': read('H', 12), 'sample_time_ms': read('Q', 14),
        'age_ms': None if age == 0xFFFF else age, 'ttl_ms': read('H', 24), 'status': status,
        'flags': {name: bool(status & (1 << bit)) for bit, name in STATUS_NAMES.items()},
        'sample_clock': clock,
        'position_frd_m': read('3f', 28), 'attitude_WB_wxyz': read('4f', 40),
        'velocity_W_mps': read('3f', 56),
        'roll_target_deg': read('h', 68) / 100, 'pitch_target_deg': read('h', 70) / 100,
        'yaw_rate_target_dps': read('h', 72) / 100,
        'tags_inliers': read('H', 74), 'max_rpe_px': None if rpe == 0xFFFF else rpe / 100,
    }


class PacketDecoder:
    """Incremental scanner: tolerates split/concatenated frames and corrupt bytes."""
    def __init__(self):
        self.pending = bytearray()

    def feed(self, data):
        self.pending.extend(data)
        decoded = []
        while True:
            pos = self.pending.find(HEADER)
            if pos < 0:
                self.pending = self.pending[-3:]
                break
            if pos:
                del self.pending[:pos]
            if len(self.pending) < FRAME_LEN:
                break
            frame = bytes(self.pending[:FRAME_LEN])
            try:
                decoded.append(decode_frame(frame))
            except ValueError:
                del self.pending[0]
                continue
            del self.pending[:FRAME_LEN]
        return decoded

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--hex', action='store_true', help='Read space-separated hex copied from TX')
    args = parser.parse_args()
    data = bytes.fromhex(args.capture.read_text(encoding='utf-8-sig')) if args.hex else args.capture.read_bytes()
    for packet in PacketDecoder().feed(data):
        print(json.dumps(packet, ensure_ascii=False))

if __name__ == '__main__':
    main()
