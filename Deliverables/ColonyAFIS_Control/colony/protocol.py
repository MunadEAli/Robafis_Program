"""Versioned newline-delimited packets shared by Webots and the robot adapter."""
import json
import math
import socket
import time

PORT = 8765
MAX_FRAME = 2048
COMMAND_TIMEOUT = 0.25
SAMPLE_MAX_AGE = 0.35


def finite(value, minimum, maximum):
    return type(value) in (int, float) and minimum <= value <= maximum and math.isfinite(value)


def vector(value, count, minimum, maximum):
    return isinstance(value, list) and len(value) == count and all(
        finite(item, minimum, maximum) for item in value
    )


def read_header(packet, kind):
    if (not isinstance(packet, dict) or packet.get("v") != 1
            or packet.get("kind") != kind or type(packet.get("seq")) is not int
            or not 0 <= packet["seq"] < 2**32):
        raise ValueError(f"Invalid {kind} packet header")


def telemetry(packet):
    read_header(packet, "telemetry")
    sample = packet.get("sample")
    if not isinstance(sample, dict) or packet.get("state") not in ("idle", "running", "stopped", "fault"):
        raise ValueError("Invalid robot state or sample")
    if not (finite(sample.get("time_s"), 0, 2**32)
            and vector(sample.get("wheel_rad"), 2, -1e8, 1e8)
            and finite(sample.get("rack_m"), -0.005, 0.1)
            and finite(sample.get("sonar_m"), 0, 20)
            and vector(sample.get("rgb"), 3, 0, 255)
            and vector(sample.get("gyro_rad_s"), 3, -100, 100)
            and vector(sample.get("accel_m_s2"), 3, -200, 200)
            and "line_offset_m" in sample
            and (sample["line_offset_m"] is None or finite(sample["line_offset_m"], -0.2, 0.2))):
        raise ValueError("Unexpected telemetry fields or units")
    for key, valid in (
        ("battery_v", lambda value: finite(value, 0, 30)),
        ("low_power", lambda value: type(value) is bool),
        ("card_present", lambda value: type(value) is bool),
        ("card_colour_coverage", lambda value: finite(value, 0, 1)),
        ("rack_stowed", lambda value: isinstance(value, bool)),
        ("line_dark_fraction", lambda value: finite(value, 0, 1)),
        ("jaw_measured_rad", lambda value: vector(value, 2, -3.2, 3.2)),
    ):
        if key in sample and not valid(sample[key]):
            raise ValueError(f"Invalid optional sensor field {key}")
    return sample


def validate_command(packet, seq, *, allow_reset=False, supervision=False):
    read_header(packet, "command")
    actions = ("idle", "drive", "stop", "reset") if allow_reset else ("idle", "drive", "stop")
    if supervision:
        actions = ("idle", "start", "stop", "resume")
        if "locate" in packet and (packet.get("action") != "resume" or type(packet["locate"]) is not bool):
            raise ValueError("Invalid position search request")
    if packet["seq"] != seq or packet.get("action") not in actions:
        raise ValueError("Unexpected command or reply sequence")
    if packet["action"] == "drive" and not (
        vector(packet.get("wheel_rad_s"), 2, -3, 3)
        and finite(packet.get("rack_m"), -0.005, 0.095)
        and finite(packet.get("jaw_rad"), -0.1, 0.35)
        and finite(packet.get("rack_speed_m_s", 0.045), 0, 0.065)
        and packet.get("rack_speed_m_s", 0.045) > 0
        and finite(packet.get("jaw_speed_rad_s", 2.0), 0, 3.0)
        and packet.get("jaw_speed_rad_s", 2.0) > 0
    ):
        raise ValueError("Unexpected actuator setpoints")


class PacketStream:
    """Framing for either a socket or a pySerial byte stream."""

    def __init__(self, connection):
        self.connection = connection
        self.socket = isinstance(connection, socket.socket)
        self.buffer = bytearray()

    def send(self, packet):
        data = json.dumps(packet, separators=(",", ":"), allow_nan=False).encode("ascii") + b"\n"
        if len(data) > MAX_FRAME:
            raise ValueError("Packet too large")
        if self.socket:
            self.connection.sendall(data)
        elif self.connection.write(data) != len(data):
            raise OSError("Short serial write")

    def receive(self, timeout):
        deadline = time.monotonic() + timeout
        while b"\n" not in self.buffer:
            if len(self.buffer) >= MAX_FRAME:
                raise ValueError("Packet too large")
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("No complete packet")
            if self.socket:
                self.connection.settimeout(remaining)
                data = self.connection.recv(512)
                if not data:
                    raise EOFError("Connection closed")
            else:
                self.connection.timeout = min(remaining, 0.05)
                data = self.connection.read(min(self.connection.in_waiting or 1, 512))
            self.buffer.extend(data)
        line, _, self.buffer = self.buffer.partition(b"\n")
        if len(line) >= MAX_FRAME:
            raise ValueError("Packet too large")
        return json.loads(line)
