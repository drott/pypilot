#!/usr/bin/env python
#
#   Copyright (C) 2026 Dominik Röttsches
#
# This Program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public
# License as published by the Free Software Foundation; either
# version 3 of the License, or (at your option) any later version.

# To switch a running pypilot instance to use the N2K IMU:
#
#   pypilot_client imu.source=canbus
#   pypilot_client imu.canbus_channel=can0   # optional, can0 is the default
#
# Both values are persistent; restart pypilot for the change to take effect.
# To revert to the built-in RTIMULib sensor:
#
#   pypilot_client imu.source=rtimu
#
# N2K BoatIMU – drop-in replacement for BoatIMU (boatimu.py) that reads
# NMEA 2000 PGNs from a Linux socketcan interface instead of RTIMULib.
#
# Supported PGNs (parsed by nmea2000_pgns.py):
#   127250  Vessel Heading      20 Hz  → heading
#   127251  Rate of Turn        20 Hz  → headingrate
#   127257  Attitude            10 Hz  → pitch, roll
#   127252  Heave               10 Hz  → (stored, not used further)
#
# Alignment note:
#   The NMEA 2000 compass is a finished instrument that already outputs angles
#   in the vessel frame.  The RTIMULib alignmentQ/alignmentCounter machinery
#   (which corrects for a raw chip's arbitrary mounting orientation) is therefore
#   not needed here.  alignmentQ and alignmentCounter are still *registered* as
#   pypilot values for UI/API compatibility, but they have no effect on the
#   computed outputs.  heading_off is the only user-adjustable trim: it shifts
#   the magnetic heading reported by the compass to account for compass-to-bow
#   misalignment.

import math
import os
import sys
import time

sys.path.append(os.path.dirname(os.path.abspath(__file__)))

from boatimu import FrequencyValue, TimeValue, QuaternionValue, heading_filter
from values import EnumProperty, Property, RangeProperty, SensorValue, StringValue

try:
    import can
except ImportError:
    can = None
    print('python-can not found; CAN bus IMU unavailable')

from nmea2000_pgns import pgn_from_id, PARSERS


class _NullProcess:
    """Stub satisfying the childprocesses interface in autopilot.py."""
    process = None


def _euler_to_quaternion(heading_deg, pitch_deg, roll_deg):
    """ZYX Euler → quaternion [w, x, y, z], matching quaternion.toeuler() convention."""
    yaw   = math.radians(heading_deg)
    pitch = math.radians(pitch_deg)
    roll  = math.radians(roll_deg)
    cy, sy = math.cos(yaw / 2),   math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cr, sr = math.cos(roll / 2),  math.sin(roll / 2)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


class N2KBoatIMU:
    """BoatIMU backed by NMEA 2000 data over Linux socketcan.

    Public interface is identical to BoatIMU so the rest of the autopilot
    stack works without changes.
    """

    def __init__(self, client, channel='can0'):
        self.client  = client
        self.channel = channel

        # Stubs: autopilot.py iterates childprocesses and accesses .process
        self.imu      = _NullProcess()
        self.auto_cal = _NullProcess()

        self._setup_values()
        self._open_bus()

        # Latest values received from CAN frames
        self._heading_rad     = None
        self._rot_rad_s       = None
        self._pitch_rad       = None
        self._roll_rad        = None
        self._heave_m         = None
        self._last_heading_ts = 0.0   # monotonic time of last PGN 127250

        # Previous-cycle values for differentiation
        self._prev_headingrate = 0.0
        self._prev_pitch_deg   = 0.0
        self._prev_roll_deg    = 0.0

        self._last_ts     = 0.0
        self._heel        = 0.0
        self._heading_off_last = 3000  # invalid sentinel to force filter snap on first read
        self.last_imuread = time.monotonic() + 4  # suppress startup failure messages

        # Offset to convert msg.timestamp (epoch) to monotonic time.
        # Computed once; small drift over a session is acceptable.
        self._epoch_to_mono = time.monotonic() - time.time()

    def _setup_values(self):
        def reg(vtype, name, *args, **kwargs):
            return self.client.register(vtype('imu.' + name, *args, **kwargs))

        self.rate        = reg(EnumProperty,  'rate',            20, [10, 20], persistent=True)
        self.frequency   = reg(FrequencyValue, 'frequency')
        # Registered for UI/API compatibility; not used in computation (see module note).
        self.alignmentQ       = reg(QuaternionValue, 'alignmentQ',      [1, 0, 0, 0], persistent=True)
        self.alignmentCounter = reg(Property,        'alignmentCounter', 0)
        self.heading_off = reg(RangeProperty, 'heading_offset',   90, -180, 180, persistent=True)
        self.uptime      = reg(TimeValue,     'uptime')
        self.warning     = reg(StringValue,   'warning', '')

        self.heading_lowpass_constant          = reg(RangeProperty, 'heading_lowpass_constant',          .2, .05, .3)
        self.headingrate_lowpass_constant      = reg(RangeProperty, 'headingrate_lowpass_constant',      .2, .05, .3)
        self.headingraterate_lowpass_constant  = reg(RangeProperty, 'headingraterate_lowpass_constant',  .1, .05, .3)

        sensornames  = ['accel', 'gyro', 'compass', 'accel.residuals', 'pitch', 'roll']
        sensornames += ['pitchrate', 'rollrate', 'headingrate', 'headingraterate', 'heel']
        sensornames += ['headingrate_lowpass', 'headingraterate_lowpass']
        directional  = ['heading', 'heading_lowpass']
        sensornames += directional

        self.SensorValues = {}
        for name in sensornames:
            self.SensorValues[name] = reg(SensorValue, name, directional=(name in directional))
        self.SensorValues['fusionQPose'] = reg(SensorValue, 'fusionQPose', fmt='%.10f')

    def _open_bus(self):
        if can is None:
            self._bus = None
            return
        try:
            self._bus = can.Bus(interface='socketcan', channel=self.channel)
            print('CAN bus IMU opened on', self.channel)
        except Exception as e:
            print('failed to open CAN bus on', self.channel, ':', e)
            self._bus = None

    # ------------------------------------------------------------------
    # CAN receive
    # ------------------------------------------------------------------

    def _drain_can(self):
        """Non-blocking: consume all queued CAN frames."""
        if not self._bus:
            return
        while True:
            msg = self._bus.recv(timeout=0)
            if msg is None:
                break
            self._parse_frame(msg)

    def _parse_frame(self, msg):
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
            self._heading_rad     = result['heading_rad']
            self._last_heading_ts = t
        elif pgn == 127251:
            self._rot_rad_s = result['rate_rad_s']
        elif pgn == 127257:
            if result.get('pitch_rad') is not None:
                self._pitch_rad = result['pitch_rad']
            if result.get('roll_rad') is not None:
                self._roll_rad = result['roll_rad']
        elif pgn == 127252:
            self._heave_m = result['heave_m']

    # ------------------------------------------------------------------
    # Public interface
    # ------------------------------------------------------------------

    def read(self):
        """Drain CAN buffer, compute outputs, update SensorValues.

        Returns the same data dict as BoatIMU.read(), or False when no
        fresh heading is available.
        """
        self._drain_can()
        t0 = time.monotonic()

        if self._heading_rad is None or t0 - self._last_heading_ts > 1.0:
            if self.frequency.value:
                self.frequency.set(False)
                for sv in self.SensorValues.values():
                    sv.set(False)
                self.uptime.reset()
            return False

        self.last_imuread = t0
        self.frequency.strobe()

        # The compass already outputs vessel-frame angles.
        # heading_off is the only user trim applied here.
        heading_deg = (math.degrees(self._heading_rad) + self.heading_off.value) % 360
        pitch_deg   = math.degrees(self._pitch_rad) if self._pitch_rad is not None else 0.0
        roll_deg    = math.degrees(self._roll_rad)  if self._roll_rad  is not None else 0.0

        # fusionQPose for downstream consumers (sensors.py GPS prediction etc.)
        fusionQPose = _euler_to_quaternion(heading_deg, pitch_deg, roll_deg)

        # Time delta for differentiation
        dt = (t0 - self._last_ts) if self._last_ts > 0 else 1.0 / self.rate.value
        self._last_ts = t0
        dt = max(dt, 1e-3)

        # Heading rate from PGN 127251; fall back to differentiation
        if self._rot_rad_s is not None:
            headingrate = math.degrees(self._rot_rad_s)
        else:
            prev_heading = (math.degrees(self._heading_rad) + self.heading_off.value) % 360
            headingrate  = (heading_deg - prev_heading) / dt

        headingraterate = (headingrate - self._prev_headingrate) / dt
        pitchrate       = (pitch_deg   - self._prev_pitch_deg)   / dt
        rollrate        = (roll_deg    - self._prev_roll_deg)     / dt

        self._prev_headingrate = headingrate
        self._prev_pitch_deg   = pitch_deg
        self._prev_roll_deg    = roll_deg

        self._heel = roll_deg * 0.03 + self._heel * 0.97

        # Snap heading lowpass filter when heading_off changes
        heading_off_changed = self.heading_off.value != self._heading_off_last
        self._heading_off_last = self.heading_off.value

        llp = 1 if heading_off_changed else self.heading_lowpass_constant.value
        heading_lowpass = heading_filter(llp, heading_deg, self.SensorValues['heading_lowpass'].value)

        llp = self.headingrate_lowpass_constant.value
        headingrate_lowpass = llp * headingrate + (1 - llp) * (
            self.SensorValues['headingrate_lowpass'].value or 0)

        llp = self.headingraterate_lowpass_constant.value
        headingraterate_lowpass = llp * headingraterate + (1 - llp) * (
            self.SensorValues['headingraterate_lowpass'].value or 0)

        data = {
            'timestamp':               t0,
            'heading':                 heading_deg,
            'pitch':                   pitch_deg,
            'roll':                    roll_deg,
            'headingrate':             headingrate,
            'pitchrate':               pitchrate,
            'rollrate':                rollrate,
            'headingraterate':         headingraterate,
            'heel':                    self._heel,
            'heading_lowpass':         heading_lowpass,
            'headingrate_lowpass':     headingrate_lowpass,
            'headingraterate_lowpass': headingraterate_lowpass,
            'fusionQPose':             fusionQPose,
            # No raw sensor vectors available from an NMEA 2000 compass:
            'accel':           [0.0, 0.0, 1.0],              # gravity placeholder
            'gyro':            [rollrate, pitchrate, headingrate],  # deg/s approx
            'compass':         False,                         # no magnetic field vector
            'accel.residuals': [0.0, 0.0, 0.0],
        }

        for name, sv in self.SensorValues.items():
            sv.set(data[name])

        self.uptime.update()
        return data

    def poll(self, calibrate=True):
        """Update warning string. No auto-calibration for an external compass."""
        pitch = self.SensorValues['pitch'].value
        roll  = self.SensorValues['roll'].value
        warnings = ''
        if pitch is not False and roll is not False:
            if abs(pitch) > 35 or abs(roll) > 35:
                warnings = 'alignment warning'
        self.warning.update(warnings)


class _SimpleMessage:
    """Minimal duck-type for can.Message used by _CanboatLogPlayer."""
    __slots__ = ('arbitration_id', 'data', 'timestamp', 'is_extended_id')

    def __init__(self, arbitration_id, data, timestamp):
        self.arbitration_id = arbitration_id
        self.data           = data
        self.timestamp      = timestamp
        self.is_extended_id = True


class _CanboatLogPlayer:
    """Plays back a canboat CSV log file via the same recv() interface as can.Bus.

    File format (one decoded PGN per line):
        ISO-timestamp,priority,pgn,src,dst,len,hex_byte,hex_byte,...

    Only lines whose PGN is in PARSERS are served; all others are skipped.
    The file is looped when exhausted.

    recv() alternates between returning one message and returning None so that
    _drain_can()'s tight loop exits cleanly after each message.
    """

    def __init__(self, path):
        self._path = path
        self._file = open(path, 'r')
        self._return_none = False  # alternates per call

    def recv(self, timeout=0):  # noqa: ARG002
        # Alternate: deliver a message, then a None, then the next message, etc.
        # This ensures _drain_can() processes one frame per outer loop iteration.
        if self._return_none:
            self._return_none = False
            return None

        while True:
            line = self._file.readline()
            if not line:
                self._file.seek(0)
                continue
            parts = line.split(',')
            if len(parts) < 7:
                continue
            try:
                priority = int(parts[1])
                pgn      = int(parts[2])
                src      = int(parts[3])
                data_len = int(parts[5])
                data     = bytes(int(x, 16) for x in parts[6:6 + data_len])
            except (ValueError, IndexError):
                continue
            if pgn not in PARSERS:
                continue

            # Reconstruct 29-bit J1939 arbitration ID
            dp  = (pgn >> 16) & 0x01
            pf  = (pgn >> 8)  & 0xFF
            ps  = pgn & 0xFF           # all target PGNs have pf >= 240 (broadcast)
            arb = (priority << 26) | (dp << 24) | (pf << 16) | (ps << 8) | src

            self._return_none = True
            return _SimpleMessage(arb, data, time.time())

    def close(self):
        self._file.close()


def main():
    from server import pypilotServer
    from client import pypilotClient

    channel = 'can0'
    logfile = None
    for arg in sys.argv[1:]:
        if arg.startswith('@'):
            logfile = arg[1:]
        elif not arg.startswith('-'):
            channel = arg

    server = pypilotServer()
    client = pypilotClient(server)
    imu = N2KBoatIMU(client, channel=channel)

    if logfile:
        print('replaying', logfile)
        imu._bus = _CanboatLogPlayer(logfile)

    FIELDS = ['heading', 'pitch', 'roll', 'heel',
              'headingrate', 'headingrate_lowpass', 'headingraterate_lowpass']

    lastprint = 0
    while True:
        t0 = time.monotonic()
        server.poll()
        client.poll()
        data = imu.read()
        imu.poll()

        if data and t0 - lastprint > 0.25:
            parts = '  '.join(f'{k} {data[k]:7.2f}' for k in FIELDS)
            sys.stdout.write('\r' + parts + '   ')
            sys.stdout.flush()
            lastprint = t0
        elif not data and t0 - lastprint > 1.0:
            source = logfile if logfile else channel
            sys.stdout.write('\rwaiting for N2K data from ' + source + '...')
            sys.stdout.flush()
            lastprint = t0

        dt = 1.0 / imu.rate.value - (time.monotonic() - t0)
        if dt > 0:
            time.sleep(dt)


if __name__ == '__main__':
    main()
