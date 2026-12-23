"""Telemetry parser, UART command formatter, and planar kinematics."""

from __future__ import annotations

from dataclasses import dataclass
import math
import re
from typing import Any

TELEMETRY_RE = re.compile(
    r"^S:(?P<sensors>[01]{8})\s+"
    r"(?P<junc>[FCLRS])(?P<valid>[VX])(?P<mode>[NM])?\s+"
    r"p(?P<p>-?\d+(?:\.\d+)?)\s+"
    r"e(?P<e>-?\d+(?:\.\d+)?)\s+"
    r"L(?P<L>-?\d+(?:\.\d+)?)\s+"
    r"R(?P<R>-?\d+(?:\.\d+)?)\s*\|\s*"
    r"EA(?P<EA>-?\d+(?:\.\d+)?)\s+"
    r"EB(?P<EB>-?\d+(?:\.\d+)?)\s+"
    r"CL(?P<CL>\d+)\s+"
    r"CR(?P<CR>\d+)\s+"
    r"Gz(?P<Gz>-?\d+(?:\.\d+)?)"
    r"(?:\s+Gf(?P<Gf>-?\d+(?:\.\d+)?))?\s+"
    r"Az(?P<Az>-?\d+(?:\.\d+)?)"
    r"(?:\s+R(?P<drive>[AMX])(?P<prof>[ANS])(?P<cap>\d+))?$"
)

JUNCTION_NAMES = {
    "F": "FOLLOW",
    "C": "CROSSING",
    "L": "TURN LEFT",
    "R": "TURN RIGHT",
    "S": "STOPPED",
}

DRIVE_NAMES = {
    "A": "Auto",
    "M": "Manual",
    "X": "Stop",
}

PROFILE_NAMES = {
    "A": "Auto IMU",
    "N": "Force Normal",
    "S": "Force Smooth",
}


def clamp(val: float, low: float, high: float) -> float:
    return max(low, min(high, val))


@dataclass
class ParserState:
    """Tracks legacy stream state when logs omit Gf or explicit N/M flags."""

    gf: float = 0.0
    mode: str = "N"


def _derive_reason(
    *,
    junction: str,
    mode: str,
    e: float,
    gf: float,
    drive_mode: str,
    profile_override: str,
) -> str:
    if drive_mode == "X":
        return "Stopped (Dashboard)"
    if drive_mode == "M":
        return "Manual Joystick"
    if profile_override == "N":
        return "Forced Normal"
    if profile_override == "S":
        return "Forced Smooth"
    if junction in ("L", "R"):
        return "Corner / Recovery (Normal)"
    if junction == "S":
        return "Line Stopped (Normal)"
    if mode == "M":
        if abs(e) >= 1.5 and abs(gf) >= 8.0 and (e * gf) <= 0.0:
            return "IR |e| >= 1.5 + IMU Agree"
        if abs(gf) >= 48.0:
            return "Tight Loop |Gf| >= 48 dps"
        if abs(gf) >= 28.0:
            return "IR + IMU |Gf| >= 28 dps"
        return "Smooth Hysteresis Hold"
    return "Straight Baseline"


def parse_telemetry_line(
    raw_line: str, state: ParserState | None = None
) -> dict[str, Any] | None:
    """Parse one UART line into a telemetry frame or boot/status log entry."""
    line = raw_line.strip()
    if not line:
        return None

    m = TELEMETRY_RE.match(line)
    if not m:
        return {"type": "log", "text": line}

    sensors_str = m.group("sensors")
    sensors = [int(ch) for ch in sensors_str]
    junction = m.group("junc")
    line_valid = m.group("valid") == "V"
    p = float(m.group("p"))
    e = float(m.group("e"))
    left_duty = float(m.group("L"))
    right_duty = float(m.group("R"))
    ea = float(m.group("EA"))
    eb = float(m.group("EB"))
    cl = int(m.group("CL"))
    cr = int(m.group("CR"))
    gz = float(m.group("Gz"))
    az = float(m.group("Az"))
    drive_mode = m.group("drive") or "A"
    profile_override = m.group("prof") or "A"
    speed_cap = int(m.group("cap") or 100)

    if state is None:
        state = ParserState()

    if m.group("Gf") is not None:
        gf = float(m.group("Gf"))
        state.gf = gf
    else:
        if junction in ("L", "R", "S"):
            state.gf = 0.0
        else:
            state.gf += 0.35 * (gz - state.gf)
        gf = round(state.gf, 1)

    explicit_mode = m.group("mode")
    if explicit_mode is not None:
        mode = explicit_mode
        state.mode = mode
    else:
        if junction in ("L", "R", "S"):
            state.mode = "N"
        elif abs(e) >= 1.5 or abs(gf) >= 25.0:
            state.mode = "M"
        elif abs(gf) <= 15.0:
            state.mode = "N"
        mode = state.mode

    reason = _derive_reason(
        junction=junction,
        mode=mode,
        e=e,
        gf=gf,
        drive_mode=drive_mode,
        profile_override=profile_override,
    )

    return {
        "type": "telemetry",
        "sensors": sensors,
        "sensors_str": sensors_str,
        "junction": junction,
        "junction_name": JUNCTION_NAMES.get(junction, junction),
        "line_valid": line_valid,
        "mode": mode,
        "mode_name": "Smooth" if mode == "M" else "Normal",
        "mode_reason": reason,
        "p": p,
        "e": e,
        "L": left_duty,
        "R": right_duty,
        "EA": ea,
        "EB": eb,
        "CL": cl,
        "CR": cr,
        "Gz": gz,
        "Gf": gf,
        "Az": az,
        "drive_mode": drive_mode,
        "drive_name": DRIVE_NAMES.get(drive_mode, "Auto"),
        "profile_override": profile_override,
        "profile_name": PROFILE_NAMES.get(profile_override, "Auto IMU"),
        "speed_cap": speed_cap,
        "raw": line,
    }


def format_command(payload: dict[str, Any]) -> str:
    """Format a dashboard command dict into a newline-terminated UART command."""
    cmd = str(payload.get("cmd", "")).strip().lower()
    if cmd == "stop":
        return "STOP\n"
    if cmd == "auto":
        return "AUTO\n"
    if cmd == "calibrate":
        return "CAL\n"
    if cmd == "joystick":
        thr = int(round(clamp(float(payload["throttle"]), -100.0, 100.0)))
        steer = int(round(clamp(float(payload["steer"]), -100.0, 100.0)))
        return f"J,{thr},{steer}\n"
    if cmd == "wheel":
        left = int(round(clamp(float(payload["left"]), -100.0, 100.0)))
        right = int(round(clamp(float(payload["right"]), -100.0, 100.0)))
        return f"W,{left},{right}\n"
    if cmd == "profile":
        prof = str(payload.get("profile", "")).strip().lower()
        mapping = {"auto": "A", "normal": "N", "smooth": "S"}
        if prof not in mapping:
            raise ValueError(f"Unsupported profile: {prof}")
        return f"P,{mapping[prof]}\n"
    if cmd == "speed":
        pct = int(round(clamp(float(payload["pct"]), 20.0, 100.0)))
        return f"V,{pct}\n"
    raise ValueError(f"Unsupported command: {cmd}")


class KinematicsTracker:
    """Integrates encoder travel + gyro Z yaw for 2D path tracking."""

    LEFT_COUNTS_PER_REV = 42.7
    RIGHT_COUNTS_PER_REV = 40.2
    WHEEL_CIRCUMFERENCE_PX = 140.0

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.heading_rad = 0.0
        self.prev_cl: int | None = None
        self.prev_cr: int | None = None

    @property
    def heading_deg(self) -> float:
        return math.degrees(self.heading_rad)

    def step(
        self,
        cl: int,
        cr: int,
        gz_dps: float,
        dt_s: float,
        l_duty: float = 0.0,
        r_duty: float = 0.0,
    ) -> tuple[float, float, float]:
        dt = max(0.0, min(dt_s, 1.0))
        dtheta = math.radians(gz_dps) * dt
        mid_heading = self.heading_rad + 0.5 * dtheta

        dist = 0.0
        if (
            self.prev_cl is not None
            and self.prev_cr is not None
            and cl >= self.prev_cl
            and cr >= self.prev_cr
        ):
            dcl = cl - self.prev_cl
            dcr = cr - self.prev_cr
            if dcl < 500 and dcr < 500:
                left_sign = -1.0 if l_duty < -2.0 else 1.0
                right_sign = -1.0 if r_duty < -2.0 else 1.0
                left_dist = (dcl / self.LEFT_COUNTS_PER_REV) * self.WHEEL_CIRCUMFERENCE_PX * left_sign
                right_dist = (dcr / self.RIGHT_COUNTS_PER_REV) * self.WHEEL_CIRCUMFERENCE_PX * right_sign
                dist = 0.5 * (left_dist + right_dist)

        self.prev_cl = cl
        self.prev_cr = cr
        self.x += dist * math.cos(mid_heading)
        self.y += dist * math.sin(mid_heading)
        self.heading_rad += dtheta
        return self.x, self.y, self.heading_deg
