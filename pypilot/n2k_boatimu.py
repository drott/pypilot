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
# Frame reading and parsing lives in n2k_imureader.py (N2KImuReader); this module
# adapts that state to the pypilot BoatIMU value interface.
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

from n2k_imureader import N2KImuReader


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
        self.reader = N2KImuReader(channel=channel)

        # Previous-cycle values for differentiation
        self._prev_headingrate = 0.0
        self._prev_pitch_deg   = 0.0
        self._prev_roll_deg    = 0.0

        self._last_ts     = 0.0
        self._heel        = 0.0
        self._heading_off_last = 3000  # invalid sentinel to force filter snap on first read
        self.last_imuread = time.monotonic() + 4  # suppress startup failure messages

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

    def read(self):
        """Drain CAN buffer, compute outputs, update SensorValues.

        Returns the same data dict as BoatIMU.read(), or False when no
        fresh heading is available.
        """
        self.reader.poll()
        t0 = time.monotonic()

        if self.reader.heading_rad is None or t0 - self.reader.last_heading_time > 1.0:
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
        heading_deg = (math.degrees(self.reader.heading_rad) + self.heading_off.value) % 360
        pitch_deg   = math.degrees(self.reader.pitch_rad) if self.reader.pitch_rad is not None else 0.0
        roll_deg    = math.degrees(self.reader.roll_rad)  if self.reader.roll_rad  is not None else 0.0

        # fusionQPose for downstream consumers (sensors.py GPS prediction etc.)
        fusionQPose = _euler_to_quaternion(heading_deg, pitch_deg, roll_deg)

        # Time delta for differentiation
        dt = (t0 - self._last_ts) if self._last_ts > 0 else 1.0 / self.rate.value
        self._last_ts = t0
        dt = max(dt, 1e-3)

        # Heading rate from PGN 127251; fall back to differentiation
        if self.reader.rate_rad_s is not None:
            headingrate = math.degrees(self.reader.rate_rad_s)
        else:
            prev_heading = (math.degrees(self.reader.heading_rad) + self.heading_off.value) % 360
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
