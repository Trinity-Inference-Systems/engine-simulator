"""The client's own table of the engine's parameter groups (sensors design, Section 7.2).

Transcribed for the client from the J1939 layouts as printed (DDEC IV and Scania pages of the
design's table), independently of the simulator's encoder tables and of the conformance
decoder's database: start byte (1-based), size in bits, resolution, offset, unit, and the
group's broadcast period for the staleness rule.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Param:
    """One parameter of a group."""

    spn: int
    byte: int
    bits: int
    resolution: float
    offset: float
    unit: str
    bit: int = 1


@dataclass(frozen=True)
class Group:
    """One parameter group: acronym, broadcast period (s, 0 for on request) and parameters."""

    acronym: str
    period_s: float
    params: tuple[Param, ...]


GROUPS: dict[int, Group] = {
    61444: Group(
        "EEC1",
        0.020,
        (
            Param(899, 1, 4, 1.0, 0.0, "state"),
            Param(512, 2, 8, 1.0, -125.0, "percent"),
            Param(513, 3, 8, 1.0, -125.0, "percent"),
            Param(190, 4, 16, 0.125, 0.0, "rpm"),
        ),
    ),
    61443: Group(
        "EEC2",
        0.050,
        (Param(91, 2, 8, 0.4, 0.0, "percent"), Param(92, 3, 8, 1.0, 0.0, "percent")),
    ),
    65266: Group("LFE", 0.100, (Param(183, 1, 16, 0.05, 0.0, "L/h"),)),
    65247: Group(
        "EEC3",
        0.250,
        (Param(514, 1, 8, 1.0, -125.0, "percent"), Param(515, 2, 16, 0.125, 0.0, "rpm")),
    ),
    65263: Group(
        "EFL/P1", 0.500, (Param(94, 1, 8, 4.0, 0.0, "kPa"), Param(100, 4, 8, 4.0, 0.0, "kPa"))
    ),
    65270: Group(
        "IC1", 0.500, (Param(102, 2, 8, 2.0, 0.0, "kPa"), Param(105, 3, 8, 1.0, -40.0, "degC"))
    ),
    65243: Group("EFL/P2", 0.500, (Param(157, 3, 16, 1.0 / 256.0, 0.0, "MPa"),)),
    65262: Group(
        "ET1",
        1.0,
        (
            Param(110, 1, 8, 1.0, -40.0, "degC"),
            Param(174, 2, 8, 1.0, -40.0, "degC"),
            Param(175, 3, 16, 0.03125, -273.0, "degC"),
        ),
    ),
    65269: Group("AMB", 1.0, (Param(108, 1, 8, 0.5, 0.0, "kPa"),)),
    65271: Group("VEP1", 1.0, (Param(168, 5, 16, 0.05, 0.0, "V"),)),
    65251: Group(
        "EC1",
        5.0,
        (
            Param(188, 1, 16, 0.125, 0.0, "rpm"),
            Param(539, 3, 8, 1.0, -125.0, "percent"),
            Param(528, 4, 16, 0.125, 0.0, "rpm"),
            Param(540, 6, 8, 1.0, -125.0, "percent"),
            Param(529, 7, 16, 0.125, 0.0, "rpm"),
            Param(541, 9, 8, 1.0, -125.0, "percent"),
            Param(530, 10, 16, 0.125, 0.0, "rpm"),
            Param(542, 12, 8, 1.0, -125.0, "percent"),
            Param(531, 13, 16, 0.125, 0.0, "rpm"),
            Param(543, 15, 8, 1.0, -125.0, "percent"),
            Param(532, 16, 16, 0.125, 0.0, "rpm"),
            Param(544, 20, 16, 1.0, 0.0, "N m"),
        ),
    ),
    65257: Group("LFC", 0.0, (Param(250, 5, 32, 0.5, 0.0, "L"),)),
    65253: Group(
        "HOURS", 0.0, (Param(247, 1, 32, 0.05, 0.0, "h"), Param(249, 5, 32, 1000.0, 0.0, "rev"))
    ),
}

PGN_DM1 = 65226
PGN_DM2 = 65227
PGN_HOURS = 65253
PGN_REQUEST = 59904
PGN_ADDRESS_CLAIMED = 60928
PGN_TP_CM = 60416
PGN_TP_DT = 60160
