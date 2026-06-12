"""
Tests for the core N2K IMU frame reader (pypilot/n2k_imureader.py).

N2KImuReader is independent of the pypilot server/client machinery, so we
can replay the recorded canboat log aava-n2k.data through CanboatLogPlayer
(defined below) and verify the parsed state directly — no pypilot instance
required.

The log contains only PGN 127250 (Vessel Heading) among the IMU PGNs, so
the golden values below are headings. They were decoded by hand from the
first 20 PGN 127250 lines of the log: heading is the little-endian uint16
at bytes 1-2, scaled by 1e-4 rad.
"""
import os
import time

import pytest

LOGFILE = os.path.join(os.path.dirname(__file__), 'data', 'aava-n2k.data')

# First 20 headings in the log, in radians (raw uint16 × 1e-4)
EXPECTED_HEADINGS_RAD = [
    3.4750, 3.5099, 3.5448, 3.4837, 3.5099,
    3.5448, 3.5273, 3.5361, 3.5099, 3.5448,
    3.5797, 3.5710, 3.5710, 3.5622, 3.5361,
    3.5099, 3.4488, 3.5273, 3.5448, 3.5361,
]


class TestMessage:
    """Minimal duck-type for can.Message used by CanboatLogPlayer."""
    __test__ = False  # not a pytest test class despite the Test* name
    __slots__ = ('arbitration_id', 'data', 'timestamp', 'is_extended_id')

    def __init__(self, arbitration_id, data, timestamp):
        self.arbitration_id = arbitration_id
        self.data           = data
        self.timestamp      = timestamp
        self.is_extended_id = True


class CanboatLogPlayer:
    """Plays back a canboat CSV log file via the same recv() interface as can.Bus.

    File format (one decoded PGN per line):
        ISO-timestamp,priority,pgn,src,dst,len,hex_byte,hex_byte,...

    Only lines whose PGN is in PARSERS are served; all others are skipped.
    recv() returns None at end of file.

    recv() alternates between returning one message and returning None so that
    N2KImuReader.poll()'s tight loop exits cleanly after each message.
    """

    def __init__(self, path):
        # Imported here (not at module load) so conftest can finish setting
        # up sys.path first.
        from nmea2000_pgns import PARSERS
        self._parsers = PARSERS
        self._file = open(path, 'r')
        self._return_none = False  # alternates per call

    def recv(self, timeout=0):  # noqa: ARG002
        # Alternate: deliver a message, then a None, then the next message, etc.
        # This ensures poll() processes one frame per outer loop iteration.
        if self._return_none:
            self._return_none = False
            return None

        while True:
            line = self._file.readline()
            if not line:
                return None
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
            if pgn not in self._parsers:
                continue

            # Reconstruct 29-bit J1939 arbitration ID
            dp  = (pgn >> 16) & 0x01
            pf  = (pgn >> 8)  & 0xFF
            ps  = pgn & 0xFF           # all target PGNs have pf >= 240 (broadcast)
            arb = (priority << 26) | (dp << 24) | (pf << 16) | (ps << 8) | src

            self._return_none = True
            return TestMessage(arb, data, time.time())

    def close(self):
        self._file.close()


@pytest.fixture
def reader():
    from n2k_imureader import N2KImuReader
    player = CanboatLogPlayer(LOGFILE)
    yield N2KImuReader(bus=player)
    player.close()


def test_first_20_headings(reader):
    # CanboatLogPlayer serves one frame per recv() (alternating with None),
    # so each poll() consumes exactly one parseable frame from the log.
    for i, expected in enumerate(EXPECTED_HEADINGS_RAD):
        reader.poll()
        assert reader.heading_rad == pytest.approx(expected, abs=1e-9), \
            'heading mismatch at frame %d' % i

    # The log carries no rate-of-turn, attitude or heave PGNs,
    # so the rest of the state must remain untouched.
    assert reader.rate_rad_s is None
    assert reader.pitch_rad is None
    assert reader.roll_rad is None
    assert reader.heave_m is None


def test_heading_timestamp_updates(reader):
    assert reader.last_heading_time == 0.0
    reader.poll()
    assert reader.last_heading_time > 0.0


def test_log_player_stops_at_eof():
    player = CanboatLogPlayer(LOGFILE)
    # recv() alternates message/None while frames remain, so two
    # consecutive Nones mean the file is exhausted.
    messages = 0
    prev_none = False
    while True:
        msg = player.recv(timeout=0)
        if msg is None:
            if prev_none:
                break
            prev_none = True
        else:
            prev_none = False
            messages += 1
    assert messages == 596  # PGN 127250 frames in aava-n2k.data
    player.close()
