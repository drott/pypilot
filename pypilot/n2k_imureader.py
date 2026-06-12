#!/usr/bin/env python
#
#   Copyright (C) 2026 Dominik Röttsches
#
# This Program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public
# License as published by the Free Software Foundation; either
# version 3 of the License, or (at your option) any later version.

# Core NMEA 2000 IMU frame reading, independent of pypilot.
#
# N2KImuReader consumes CAN frames (from a socketcan bus or any object with
# a compatible recv() interface), parses the IMU related PGNs via
# nmea2000_pgns.py and keeps the latest decoded values as internal state:
#
#   127250  Vessel Heading      → heading_rad, last_heading_time
#   127251  Rate of Turn        → rate_rad_s
#   127257  Attitude            → pitch_rad, roll_rad
#   127252  Heave               → heave_m
#
# The pypilot-facing wrapper lives in n2k_boatimu.py.

import os
import sys
import time

sys.path.append(os.path.dirname(os.path.abspath(__file__)))

try:
    import can
except ImportError:
    can = None

from nmea2000_pgns import pgn_from_id, PARSERS


class N2KImuReader:
    """Reads and parses NMEA 2000 IMU PGNs from a CAN bus into internal state."""

    def __init__(self, bus=None, channel=None):
        """Use an explicit bus object, or open socketcan on the given channel."""
        self.bus = bus
        if bus is None and channel is not None:
            self.open_bus(channel)

        # Latest values received from CAN frames
        self.heading_rad       = None
        self.rate_rad_s        = None
        self.pitch_rad         = None
        self.roll_rad          = None
        self.heave_m           = None
        self.last_heading_time = 0.0   # monotonic time of last PGN 127250

        # Offset to convert msg.timestamp (epoch) to monotonic time.
        # Computed once; small drift over a session is acceptable.
        self._epoch_to_mono = time.monotonic() - time.time()

    def open_bus(self, channel):
        if can is None:
            print('python-can not found; CAN bus IMU unavailable')
            return
        try:
            self.bus = can.Bus(interface='socketcan', channel=channel)
            print('CAN bus IMU opened on', channel)
        except Exception as e:
            print('failed to open CAN bus on', channel, ':', e)

    def poll(self):
        """Non-blocking: consume all queued CAN frames."""
        if not self.bus:
            return
        while True:
            msg = self.bus.recv(timeout=0)
            if msg is None:
                break
            self.parse_frame(msg)

    def parse_frame(self, msg):
        if not msg.is_extended_id:
            return
        pgn = pgn_from_id(msg.arbitration_id)
        parser = PARSERS.get(pgn)
        if parser is None:
            return
        result = parser(bytes(msg.data))
        if result is None:
            return
        t = msg.timestamp + self._epoch_to_mono
        if pgn == 127250:
            self.heading_rad       = result['heading_rad']
            self.last_heading_time = t
        elif pgn == 127251:
            self.rate_rad_s = result['rate_rad_s']
        elif pgn == 127257:
            if result.get('pitch_rad') is not None:
                self.pitch_rad = result['pitch_rad']
            if result.get('roll_rad') is not None:
                self.roll_rad = result['roll_rad']
        elif pgn == 127252:
            self.heave_m = result['heave_m']
