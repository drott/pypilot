#!/usr/bin/env python
#
#   Copyright (C) 2026 Sean D'Epagnier
#
# This Program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public
# License as published by the Free Software Foundation; either
# version 3 of the License, or (at your option) any later version.

# NMEA 2000 PGN parsing for CAN bus IMU data.
#
# Reference: https://canboat.github.io/canboat/canboat.html
# CAN ID format follows J1939/ISO 11783-3 (29-bit extended frames).

import struct


def pgn_from_id(arbitration_id):
    """Extract the PGN from a 29-bit NMEA 2000 / J1939 CAN arbitration ID.

    J1939 29-bit ID layout (MSB→LSB):
      bits 28-26  Priority (3)
      bit  25     Reserved (1)
      bit  24     Data Page / DP (1)
      bits 23-16  PDU Format / PF (8)
      bits 15-8   PDU Specific / PS — group extension if PF ≥ 240 (8)
      bits  7-0   Source Address / SA (8)

    When PF ≥ 240 the message is a broadcast and PS is a group extension
    that is part of the PGN.  When PF < 240 the message is peer-to-peer
    and PS carries the destination address (not part of the PGN).
    """
    pf = (arbitration_id >> 16) & 0xFF
    dp = (arbitration_id >> 24) & 0x01
    if pf >= 240:
        ps = (arbitration_id >> 8) & 0xFF
        return (dp << 16) | (pf << 8) | ps
    return (dp << 16) | (pf << 8)


def src_from_id(arbitration_id):
    """Return the source address from a J1939 CAN arbitration ID."""
    return arbitration_id & 0xFF


# ---------------------------------------------------------------------------
# Per-PGN parsers
# Each returns a dict on success or None when the data is not available /
# too short to parse.
# ---------------------------------------------------------------------------

# N/A sentinels per the NMEA 2000 specification
_NA_U8  = 0xFF
_NA_U16 = 0xFFFF
_NA_I16 = 0x7FFF
_NA_I32 = 0x7FFFFFFF


def parse_127250(data):
    """PGN 127250 – Vessel Heading (8 bytes, single-frame).

    Fields
    ------
    SID        uint8   sequence ID
    Heading    uint16  ×1e-4 rad  (0 … 2π)
    Deviation  int16   ×1e-4 rad  (signed)
    Variation  int16   ×1e-4 rad  (signed)
    Reference  2 bits  0=True, 1=Magnetic, 2=Error, 3=Null

    Returns dict with keys: sid, heading_rad, deviation_rad, variation_rad, reference
    deviation_rad / variation_rad may be None if not available.
    """
    if len(data) < 8:
        return None
    sid = data[0]
    heading_raw = struct.unpack_from('<H', data, 1)[0]
    if heading_raw == _NA_U16:
        return None
    deviation_raw = struct.unpack_from('<h', data, 3)[0]
    variation_raw = struct.unpack_from('<h', data, 5)[0]
    reference = data[7] & 0x03

    return {
        'sid': sid,
        'heading_rad': heading_raw * 1e-4,
        'deviation_rad': deviation_raw * 1e-4 if deviation_raw != _NA_I16 else None,
        'variation_rad': variation_raw * 1e-4 if variation_raw != _NA_I16 else None,
        'reference': reference,
    }


def parse_127251(data):
    """PGN 127251 – Rate of Turn (5 bytes, single-frame).

    Fields
    ------
    SID          uint8   sequence ID
    Rate of Turn int32   ×3.125e-8 rad/s  (signed)

    Returns dict with keys: sid, rate_rad_s
    """
    if len(data) < 5:
        return None
    sid = data[0]
    rate_raw = struct.unpack_from('<i', data, 1)[0]
    if rate_raw == _NA_I32:
        return None

    return {
        'sid': sid,
        'rate_rad_s': rate_raw * 3.125e-8,
    }


def parse_127257(data):
    """PGN 127257 – Attitude (7 bytes, single-frame).

    Fields
    ------
    SID    uint8   sequence ID
    Yaw    int16   ×1e-4 rad  (signed)
    Pitch  int16   ×1e-4 rad  (signed)
    Roll   int16   ×1e-4 rad  (signed)

    Returns dict with keys: sid, yaw_rad, pitch_rad, roll_rad.
    Individual angle fields may be None when not available.
    Returns None only when *all* angles are unavailable.
    """
    if len(data) < 7:
        return None
    sid = data[0]
    yaw_raw   = struct.unpack_from('<h', data, 1)[0]
    pitch_raw = struct.unpack_from('<h', data, 3)[0]
    roll_raw  = struct.unpack_from('<h', data, 5)[0]

    yaw_rad   = yaw_raw   * 1e-4 if yaw_raw   != _NA_I16 else None
    pitch_rad = pitch_raw * 1e-4 if pitch_raw != _NA_I16 else None
    roll_rad  = roll_raw  * 1e-4 if roll_raw  != _NA_I16 else None

    if yaw_rad is None and pitch_rad is None and roll_rad is None:
        return None

    return {
        'sid': sid,
        'yaw_rad': yaw_rad,
        'pitch_rad': pitch_rad,
        'roll_rad': roll_rad,
    }


def parse_127252(data):
    """PGN 127252 – Heave (≥3 bytes, single-frame).

    Fields
    ------
    SID    uint8   sequence ID
    Heave  int16   ×0.001 m  (signed, positive = upward)

    Returns dict with keys: sid, heave_m
    """
    if len(data) < 3:
        return None
    sid = data[0]
    heave_raw = struct.unpack_from('<h', data, 1)[0]
    if heave_raw == _NA_I16:
        return None

    return {
        'sid': sid,
        'heave_m': heave_raw * 0.001,
    }


# Dispatch table for convenient use in a receive loop
PARSERS = {
    127250: parse_127250,
    127251: parse_127251,
    127252: parse_127252,
    127257: parse_127257,
}
