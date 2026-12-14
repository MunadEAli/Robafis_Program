"""Governor state and the common navigation loop for both connections."""
from collections import deque
from dataclasses import dataclass, replace
import json
from pathlib import Path
import runpy
import socket
from threading import Event, Lock
import time

from .protocol import PacketStream, SAMPLE_MAX_AGE, finite, telemetry, validate_command


@dataclass(frozen=True)
class Status:
    link: str = "Waiting for robot"
    robot_state: str = "unknown"
    phase: str = "ready"
    sample: dict | None = None
    command: dict | None = None
    at: float = 0.0
    fault_reason: str | None = None
    supervision: dict | None = None

    def ready_at(self, now):
        return (self.robot_state == "idle" and self.sample is not None
                and self.sample.get("rack_stowed", True) and now - self.at < SAMPLE_MAX_AGE)


EVENTS = {
    "face_lane": (None, "Stationary gyro bias measured"),
    "seek_stripe": (None, "Gyro bias measured. Driving forward toward the stripe"),
    "centre_axle": (None, "Both stripe edges detected. Advancing the axle to the crossing"),
    "lane": (None, "Approach turn settled"),
    "face_source": (None, "Approach stripe detected"),
    "confirm_source_line": (None, "Alignment turn settled"),
    "scan": ("confirm_source_line", "Stripe acquired and tracking confirmed"),
    "align": (None, "Sonar edges recorded"),
    "grasp": (None, "Resource colour confirmed. Pickup attempted"),
    "carry": (None, "Resource still visible after retraction"),
    "confirm_drop_line": (None, "Delivery turn settled"),
    "extend_drop": (None, "Stripe reacquired. Destination within estimated reach"),
    "release": (None, "Rack at destination. Release commanded"),
    "hold": (None, "Sequence complete"),
}


class Governor:
    def __init__(self, reload_navigation=False, mission=None, destination="HABITAT", observe_after=False,
                 supervised=False):
        self.reload_navigation = reload_navigation
        self.mission = mission
        self.destination = destination
        self.observe_after = observe_after
        self.supervised = supervised
        self.locate_on_resume = False
        self.boot = None
        self.lock = Lock()
        self.mode = "idle"
        self.status = Status()
        self.navigation = None
        self.epoch = None
        self.wheel_origin = None
        self.events = deque(maxlen=80)
        self.record = None
        self.stop_requested_at = None
        self.stop_sent_at = None
        self.stop_ack_at = None
        self.stationary_at = None
        self.outage_at = None
        self.last_stop_sequence = None
        self.maintenance_at = None
        self.maintenance_duration = None

    def begin_maintenance(self):
        with self.lock:
            if self.stop_requested_at is None or self.mode != "stop" or self.maintenance_at is not None:
                return False
            self.maintenance_at = time.monotonic()
            self.log(self.elapsed(), "Maintainer confirmed physical stationary state and began work")
            return True

    def maintenance_time(self):
        with self.lock:
            return (time.monotonic() - self.maintenance_at
                    if self.maintenance_at is not None else self.maintenance_duration)

    def log(self, elapsed, message):
        self.events.append((elapsed, message))
        if self.record is not None:
            self.record.write(json.dumps(dict(event=message, elapsed_s=elapsed,
                                              host_event_ns=time.monotonic_ns())) + "\n")

    def safety_state(self):
        with self.lock:
            return (self.stop_requested_at, self.stop_sent_at, self.stop_ack_at,
                    self.stationary_at, self.outage_at)

    def current(self):
        with self.lock:
            return self.status, self.mode

    def event_history(self):
        with self.lock:
            return tuple(self.events)

    def start(self):
        with self.lock:
            if self.mode == "idle" and self.status.ready_at(time.monotonic()):
                if self.supervised:
                    if self.status.sample["start_profile"] != self.mission:
                        raise ValueError("Governor and robot placement settings differ.")
                    self.events.clear()
                    self.log(0.0, "Start requested")
                    self.mode = "start"
                    return True
                if self.reload_navigation and self.status.sample.get("start_profile") != self.mission:
                    raise ValueError("Governor mode and Webots start placement must match. Check the world and launch settings.")
                if self.reload_navigation:
                    # Execute the current source, including saves made within one second.
                    source = Path(__file__).with_name("navigation.py")
                    module = runpy.run_path(str(source), run_name=f"{__package__}.navigation")
                    navigation = (module["SelfTest"](self.mission, module["SPEED_MULTIPLIER"],
                                                     self.destination, self.observe_after)
                                  if self.mission else module["Navigation"]())
                else:
                    from .navigation import Navigation, SelfTest, SPEED_MULTIPLIER

                    navigation = (SelfTest(self.mission, SPEED_MULTIPLIER, self.destination, self.observe_after)
                                  if self.mission else Navigation())
                self.navigation = navigation
                self.events.clear()
                self.log(0.0, "Start accepted")
                self.mode = "drive"
                return True
            return False

    def reset_simulation(self):
        with self.lock:
            if self.reload_navigation:
                self.mode = "reset"

    def stop(self):
        with self.lock:
            self.mode = "stop"
            if self.stop_requested_at is None:
                self.stop_requested_at = time.monotonic()
                self.log(self.elapsed(), "Emergency stop requested locally")

    def elapsed(self):
        if self.status.supervision:
            return self.status.supervision["elapsed_s"]
        if self.epoch is None or self.status.sample is None:
            return 0.0
        return self.status.sample["time_s"] - self.epoch

    def connect(self):
        with self.lock:
            if self.supervised:
                return
            self.mode = "idle"
            self.navigation = None
            self.epoch = None
            self.wheel_origin = None
            self.status = Status(link="Waiting for telemetry")
            self.stop_requested_at = self.stop_sent_at = self.stop_ack_at = self.stationary_at = None
            self.last_stop_sequence = None
            self.outage_at = None

    def disconnected(self, reason):
        with self.lock:
            if self.outage_at is None and self.status.sample is not None:
                self.outage_at = time.monotonic()
                self.log(self.elapsed(), reason)
            if not (self.supervised and self.mode == "idle" and self.status.robot_state in ("unknown", "idle")):
                self.mode = "stop"
            if self.supervised:
                self.status = replace(self.status, link=reason, at=0)
            else:
                self.status = Status(link=reason)

    def resume(self, *, placement_confirmed=False, locate=False):
        with self.lock:
            if self.can_resume(self.status, time.monotonic()):
                if locate and self.status.supervision.get("can_locate") is not True:
                    return False
                self.locate_on_resume = locate
                if locate:
                    self.log(self.elapsed(), "Resume requested with unknown position")
                elif placement_confirmed:
                    self.log(self.elapsed(), "Maintainer confirmed the agreed recovery placement")
                if self.maintenance_at is not None:
                    self.maintenance_duration = time.monotonic() - self.maintenance_at
                    self.maintenance_at = None
                    self.log(self.elapsed(), f"Maintenance elapsed {self.maintenance_duration:.1f} host seconds")
                self.mode = "resume"
                self.log(self.elapsed(), "Resume requested")
                return True
            return False

    def can_resume(self, status, now):
        return (self.supervised and self.mode == "stop" and status.supervision is not None
                and status.robot_state == "stopped" and status.supervision["resume_ready"]
                and now - status.at < SAMPLE_MAX_AGE)

    def supervision_response(self, packet, sample):
        data = packet.get("supervision")
        if (not isinstance(data, dict) or not isinstance(data.get("boot"), str)
                or not isinstance(data.get("report"), dict)
                or not finite(data.get("elapsed_s"), 0, 2**32)
                or not all(type(data.get(key)) is bool for key in ("stationary", "resume_ready"))
                or data.get("recovery") not in ("return", "in-place")
                or not isinstance(data.get("firmware"), str)
                or (data.get("stop_reason") is not None and not isinstance(data["stop_reason"], str))):
            raise ValueError("Expected a supervised robot endpoint")
        if data.get("duration_s") and data.get("locate_mode") != "border":
            data = dict(data, can_locate=False)
        state = packet["state"]
        if self.boot != data["boot"]:
            if self.boot is not None:
                self.log(self.elapsed(), "Endpoint rebooted. Run state needs reconciliation.")
                self.mode = "stop"
            elif state in ("running", "stopped", "fault"):
                self.mode = "stop"
            self.stop_sent_at = self.stop_ack_at = self.stationary_at = None
            self.last_stop_sequence = None
            self.boot = data["boot"]
        elapsed = data["elapsed_s"]
        ack = data.get("ack")
        if ack is not None:
            if (not isinstance(ack, list) or len(ack) != 4
                    or type(ack[0]) is not int or not 0 <= ack[0] < packet["seq"]
                    or ack[1] not in ("idle", "start", "stop", "resume")
                    or ack[2] not in ("idle", "running", "stopped", "fault")
                    or not finite(ack[3], 0, sample["time_s"])):
                raise ValueError("Invalid supervision acknowledgement")
        if self.outage_at is not None:
            self.log(elapsed, "Telemetry restored")
            self.outage_at = None
        if ack and ack[1] == "stop" and self.last_stop_sequence == ack[0] and self.stop_ack_at is None:
            self.stop_ack_at = time.monotonic()
            self.log(elapsed, "Endpoint acknowledged emergency stop")
        if state == "stopped" and data["stationary"] and self.stationary_at is None:
            self.stationary_at = time.monotonic()
            self.log(elapsed, "Endpoint reports stationary wheel, gyro, rack and jaw samples")
        if state == "running" and self.mode in ("start", "resume"):
            self.log(elapsed, "Endpoint accepted " + self.mode)
            self.stop_requested_at = self.stop_sent_at = self.stop_ack_at = self.stationary_at = None
            self.last_stop_sequence = None
            self.mode = "monitor"
        elif self.mode in ("start", "resume") and ack and ack[1] == self.mode:
            self.log(elapsed, "Endpoint declined " + self.mode)
            self.mode = "stop"
        if state == "stopped" and self.mode != "resume":
            self.mode = "stop"
        command = data["report"]
        phase = command.get("phase", "ready")
        if state == "stopped" and self.status.robot_state != "stopped":
            self.log(elapsed, "Endpoint stopped · " + (data["stop_reason"] or "unknown reason"))
        if phase != self.status.phase and phase in EVENTS:
            previous, message = EVENTS[phase]
            if previous is None or previous == self.status.phase:
                self.log(elapsed, message)
        previous = self.status.command or {}
        observed = command.get("territory_observed_at_s")
        if observed is not None and observed != previous.get("territory_observed_at_s") and not data.get("power_recovery"):
            self.log(elapsed, f"Environmental card observed · {command.get('territory_known')}")
        if command.get("failed_observation_s") is not None and command["failed_observation_s"] != previous.get("failed_observation_s"):
            self.log(elapsed, "Environmental observation unreadable")
        if state == "running" and command.get("target_station") != previous.get("target_station"):
            self.log(elapsed, f"Target changed · {command.get('target_station') or 'unassigned'}")
        if state == "running" and command.get("released") and not previous.get("released"):
            self.log(elapsed, f"Release inferred at {command.get('destination', 'destination')}")
        for name, count in (command.get("infrastructure_inferred") or {}).items():
            if state == "running" and count > (previous.get("infrastructure_inferred") or {}).get(name, 0):
                self.log(elapsed, f"Construction inferred · {name} × {count}")
        self.status = Status("Connected", state, phase, sample, dict(command, elapsed_s=elapsed),
                             time.monotonic(), data["stop_reason"], data)
        return dict(v=1, kind="command", seq=packet["seq"], boot=self.boot,
                    action=self.mode if self.mode in ("start", "stop", "resume") else "idle",
                    **({"locate": True} if self.mode == "resume" and self.locate_on_resume else {}))

    def respond(self, packet):
        sample = dict(telemetry(packet), start_profile=packet.get("start_profile"))
        with self.lock:
            if self.supervised:
                return self.supervision_response(packet, sample)
            if "supervision" in packet:
                raise ValueError("Launch the Governor with --supervised for this world")
            robot_state = packet["state"]
            if self.mode != "reset" and robot_state in ("stopped", "fault"):
                self.mode = "stop"
            reply = {"v": 1, "kind": "command", "seq": packet["seq"], "action": self.mode}
            display = reply
            phase = {"idle": "ready", "reset": "reset requested"}.get(self.mode, "stop requested")
            fault_reason = self.status.fault_reason
            if self.mode == "drive":
                if self.epoch is None:
                    self.epoch = sample["time_s"]
                    self.wheel_origin = sample["wheel_rad"]
                normalized = dict(
                    sample, time_s=sample["time_s"] - self.epoch,
                    wheel_rad=[angle - origin for angle, origin in zip(sample["wheel_rad"], self.wheel_origin)],
                )
                reply.update(self.navigation.step(normalized))
                phase = reply["phase"]
                if phase == "fault":
                    self.mode = reply["action"] = "stop"
                    fault_reason = reply.get("fault_reason") or "Navigation stopped after a fault."
            validate_command(reply, packet["seq"], allow_reset=self.reload_navigation)
            if phase != self.status.phase:
                if phase == "fault":
                    self.events.append((normalized["time_s"], fault_reason))
                elif phase in EVENTS and reply.get("mission"):
                    previous, message = EVENTS[phase]
                    if previous is None or previous == self.status.phase:
                        if phase == "hold" and reply.get("released"):
                            message = "Release inferred from gripper reading. World result scored by trial observer"
                        self.events.append((normalized["time_s"], message))
            if robot_state == "stopped" and self.status.robot_state != "stopped":
                self.events.append((self.elapsed(), "Robot endpoint confirmed stop"))
            if self.mode == "stop" and "phase" not in reply and self.status.command:
                display = {**self.status.command, **reply}
            self.status = Status("Connected", robot_state, phase, sample, display, time.monotonic(), fault_reason)
            return reply


def serve_connection(governor, connection, closing, record):
    governor.connect()
    stream = PacketStream(connection)
    last_sequence = -1
    last_sample = -1.0
    while not closing.is_set():
        packet = stream.receive(SAMPLE_MAX_AGE)
        received_at = time.monotonic_ns()
        reply = governor.respond(packet) if last_sequence == -1 else checked_response(
            governor, packet, last_sequence, last_sample
        )
        stream.send(reply)
        if governor.supervised and reply["action"] == "stop":
            with governor.lock:
                governor.last_stop_sequence = reply["seq"]
                if governor.stop_sent_at is None:
                    governor.stop_sent_at = time.monotonic()
                    governor.log(governor.elapsed(), "Stop command sent to endpoint")
        last_sequence = packet["seq"]
        last_sample = packet["sample"]["time_s"]
        if record is not None:
            record.write(json.dumps({"telemetry": packet, "command": reply,
                                     "host_received_ns": received_at,
                                     "host_sent_ns": time.monotonic_ns()}) + "\n")


def checked_response(governor, packet, last_sequence, last_sample):
    if not isinstance(packet, dict) or type(packet.get("seq")) is not int or packet["seq"] <= last_sequence:
        raise ValueError("Stale telemetry sequence")
    if telemetry(packet)["time_s"] <= last_sample:
        raise ValueError("Stale sensor timestamp")
    return governor.respond(packet)


def run_transport(governor, address, serial_path, baud, closing: Event, record):
    governor.record = record
    failures = (OSError, ValueError, EOFError, ImportError, OverflowError, KeyError, TypeError)
    try:
        if serial_path:
            import serial

            while not closing.is_set():
                try:
                    with serial.Serial(serial_path, baudrate=baud, timeout=0.05, write_timeout=0.15) as connection:
                        serve_connection(governor, connection, closing, record)
                except failures as error:
                    governor.disconnected(f"Serial connection interrupted · {error}")
                    closing.wait(.5)
            return

        with socket.socket() as listener:
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind(address)
            listener.listen(1)
            listener.settimeout(0.15)
            while not closing.is_set():
                try:
                    connection, _ = listener.accept()
                except TimeoutError:
                    continue
                with connection:
                    try:
                        serve_connection(governor, connection, closing, record)
                    except failures as error:
                        governor.disconnected(f"Disconnected · {error}")
    except failures as error:
        governor.disconnected(f"Connection error · {error}")
