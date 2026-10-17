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

FRAME_LEN = 108
HEADER = bytes.fromhex('AA 55 06 66')
STATUS_NAMES = (
    'position_valid', 'attitude_valid', 'velocity_valid', 'predicted',
    'reacquiring', 'position_rejected', 'pose_quality_rejected',
    'guidance_enabled', 'command_valid', 'command_predicted', 'command_fading',
    'temporal_reset', 'video', 'status_only', 'default_mount', 'sample_time_valid',
)

def decode_frame(frame):
    """Validate one complete frame; return fields without deciding data adoption."""
    if len(frame) != FRAME_LEN or frame[:4] != HEADER:
        raise ValueError('Unexpected visual packet header or length')
    if binascii.crc_hqx(frame[2:106], 0xFFFF) != struct.unpack_from('<H', frame, 106)[0]:
        raise ValueError('CRC mismatch')
    def read(fmt, offset):
        result = struct.unpack_from('<' + fmt, frame, offset)
        return result[0] if len(result) == 1 else list(result)
    status = read('H', 36)
    return {
        'session': read('Q', 4), 'seq': read('H', 12),
        'sample_time_ms': read('Q', 14), 'receive_time_ms': read('Q', 22),
        'age_ms': read('I', 30), 'ttl_ms': read('H', 34), 'status': status,
        'flags': {name: bool(status & (1 << bit)) for bit, name in enumerate(STATUS_NAMES)},
        'position_frd_m': read('3f', 38), 'attitude_WB_wxyz': read('4f', 50),
        'velocity_W_mps': read('3f', 66),
        'roll_target_deg': read('h', 78) / 100,
        'pitch_target_deg': read('h', 80) / 100,
        'yaw_rate_target_dps': read('h', 82) / 100,
        'tags_detected': read('H', 84), 'tags_inliers': read('H', 86),
        'max_rpe_px': read('f', 88), 'total_area_px': read('f', 92),
        'area_score': read('f', 96), 'reject_code': read('B', 100),
        'time_source': read('B', 101), 'frame_id': read('I', 102),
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
