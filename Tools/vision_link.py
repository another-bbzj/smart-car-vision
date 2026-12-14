#!/usr/bin/env python3
"""Orange Pi reference encoder for the F407 observation interface.

No image algorithm is included. Call VisionSender with actual camera results.
Offline test vector: python Tools/vision_link.py --hex track
"""
import argparse
import binascii
import secrets
import struct


def frame(kind, sequence, session, payload=b'', processing_age_ms=0, version=1):
    if kind not in (0, 1, 2) or not 0 <= sequence <= 65535 or not 1 <= session <= 0xffffffff:
        raise ValueError('invalid type, sequence or session')
    lengths = {0: (0,), 1: (16, 18), 2: (10,)}
    if version not in (1, 2, 3) or len(payload) not in lengths[kind]:
        raise ValueError('invalid version or payload length')
    if kind != 1 and version != 1:
        raise ValueError('only TYPE=1 supports v2/v3')
    if (version == 3) != (len(payload) == 18):
        raise ValueError('TYPE=1 v3 must carry 18 bytes; v1/v2 carry 16')
    if not 0 <= processing_age_ms <= 200:
        raise ValueError('invalid age')
    if kind == 0 and processing_age_ms:
        raise ValueError('HELLO age must be zero')
    body = struct.pack('>BBHHIH', version, kind, len(payload), sequence, session, processing_age_ms) + payload
    return b'\xa5\x5a' + body + struct.pack('>H', binascii.crc_hqx(body, 0xffff))


def track_payload(valid_mask=0, confidence=0, lateral_mm=0, heading_mrad=0,
                  curvature_milli=0, element=0, tag_id=255, distance_mm=0,
                  track_curvature_milli=0, far_curvature_milli=0):
    values = (valid_mask, confidence, lateral_mm, heading_mrad, curvature_milli, element, tag_id, distance_mm)
    has_track = bool(valid_mask & 32)
    has_far = bool(valid_mask & 64)
    if any(not isinstance(x, int) for x in values + (track_curvature_milli, far_curvature_milli)):
        raise ValueError('wire fields must be integers')
    if (not 0 <= valid_mask <= 127 or (valid_mask & 16 and not valid_mask & 4)
            or not 0 <= confidence <= 1000
            or not -1000 <= lateral_mm <= 1000 or not -3142 <= heading_mrad <= 3142
            or not -20000 <= curvature_milli <= 20000 or not 0 <= element <= 9
            or tag_id not in (*range(8), 255) or not 0 <= distance_mm <= 65535
            or (not has_track and track_curvature_milli)
            or (has_track and not -20000 <= track_curvature_milli <= 20000)
            or (not has_far and far_curvature_milli)
            or (has_far and not -20000 <= far_curvature_milli <= 20000)):
        raise ValueError('track observation outside protocol range')
    # 16 字节基础载荷：第 14..15 字节是 v2 的 trackCurvature（v1 必须为 0）。
    payload = struct.pack('>HHhhhBBHh', *values,
                          track_curvature_milli if has_track else 0)
    if has_far:
        payload += struct.pack('>h', far_curvature_milli)
    return payload


def tile_payload(index, cells):
    if index not in range(4) or len(cells) != 9 or any(not isinstance(x, int) or not 0 <= x <= 6 for x in cells):
        raise ValueError('tile needs index 0..3 and nine cells 0..6 (zero means blank)')
    return bytes([index, *cells])


class VisionSender:
    def __init__(self, port, session=None):
        self.port = port
        self.session = session if session is not None else (secrets.randbits(32) or 1)
        self.sequence = 0

    def _write(self, data):
        if self.port.write(data) != len(data):
            raise OSError('partial vision frame write')

    def hello(self):
        """Call once with the chassis STOPPED; no ACK exists in this receive-only v1 interface."""
        self._write(frame(0, 0, self.session))

    def _send(self, kind, payload, processing_age_ms, version=1):
        sequence = (self.sequence + 1) & 65535
        data = frame(kind, sequence, self.session, payload, processing_age_ms, version)
        self._write(data)
        self.sequence = sequence

    def send_track(self, processing_age_ms=0, **observation):
        payload = track_payload(**observation)
        mask = observation.get('valid_mask', 0)
        version = 3 if mask & 64 else (2 if mask & 32 else 1)
        self._send(1, payload, processing_age_ms, version)

    def send_tile(self, index, cells, processing_age_ms=0):
        self._send(2, tile_payload(index, cells), processing_age_ms)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hex', required=True, choices=['hello', 'track', 'tile'])
    args = parser.parse_args()
    payload = b'' if args.hex == 'hello' else track_payload() if args.hex == 'track' else tile_payload(0, [0] * 9)
    print(frame({'hello': 0, 'track': 1, 'tile': 2}[args.hex], 0 if args.hex == 'hello' else 1, 123, payload).hex(' ').upper())


if __name__ == '__main__':
    main()
