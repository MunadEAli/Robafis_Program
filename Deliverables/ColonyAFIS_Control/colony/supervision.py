"""Robot-side supervision shared by Webots and the connection rehearsal."""

import json
from types import SimpleNamespace
from uuid import uuid4

from math import cos, sin

from .arena import CHASSIS_FOOTPRINTS, SOURCES, footprint, gripper_point, overlaps
from .navigation import SPEED_MULTIPLIER, WHEEL_RADIUS_M, SelfTest, resource_colour
from .protocol import COMMAND_TIMEOUT, MAX_FRAME, finite, validate_command

FIRMWARE = "webots-supervision-5"
REPORT_FIELDS = (
    "phase", "mission", "target_station", "destination", "station", "quality",
    "requested_resource", "candidate", "object_seen", "detected", "collected", "released",
    "territory_known", "territory_observed_at_s", "infrastructure_inferred", "deliveries_inferred",
    "estimate_m", "heading_deg", "frame_side", "x_allowance_m", "turn", "wheel_rad_s",
    "rack_m", "jaw_rad", "rack_speed_m_s", "jaw_speed_rad_s", "apparent_width_m", "motion_m_s",
    "decision", "deposits", "ingredients", "failed_observation_s", "dwell", "position_reference",
)


def wire_precision(value):
    if isinstance(value, float):
        return round(value, 6)
    if isinstance(value, list):
        return [wire_precision(item) for item in value]
    if isinstance(value, dict):
        return {key: wire_precision(item) for key, item in value.items()}
    return value


class Endpoint:
    def __init__(self, devices, placement, recovery="return", match_duration=None, layout=None, stability=None, checkpoint=None, interrupted=False, fixed_border_search=False):
        self.devices = devices
        self.placement = placement
        self.recovery = recovery
        self.locate_mode = ("panel" if match_duration is None else "border" if fixed_border_search else None)
        self.can_locate = recovery == "return" and self.locate_mode is not None
        self.match_duration = match_duration
        self.layout = layout
        self.stability = stability
        self.boot = uuid4().hex[:12]
        self.state = "idle"
        self.mission = None
        self.epoch = None
        self.mission_epoch = None
        self.stop_reason = None
        self.last_ack = None
        self.completed = False
        self.delivery_inferred = False
        self.cargo_at_stop = None
        self.report = {}
        self.observed_at = None
        self.observation_sample = None
        self.previous_sample = None
        self.still_since = None
        self.deposit_entry = {}
        self.checkpoint = checkpoint
        self.search = None
        self.recovery_reference = None
        self.saved_progress = None
        self.checkpoint_value = None
        self.rebooted_in_match = interrupted
        if interrupted:
            self.state = "stopped"
            self.stop_reason = "Endpoint restarted during an active match"
            self.restore_progress()

    def restore_progress(self):
        try:
            saved = json.loads(self.checkpoint.read_text())
            if saved["placement"] != self.placement or saved["duration"] != self.match_duration:
                return
            epoch = saved["epoch"]
            observed = saved["observed_at"]
            progress = SimpleNamespace(**saved["progress"])
            required = ("sources_seen", "source_observed", "source_status", "bins", "buildings")
            if (not finite(epoch, 0, 2**32) or (observed is not None and not finite(observed, 0, 720))
                    or type(saved["uncertain_cargo"]) is not bool
                    or not all(isinstance(getattr(progress, key, None), dict) for key in required)
                    or not 0 <= progress.deliveries <= 2**16 or not 0 <= progress.stability_visits <= 2**16):
                return
            self.epoch = epoch
            self.observed_at = observed
            self.cargo_at_stop = "Uncertain" if saved["uncertain_cargo"] else None
            self.report = dict(phase="ready", mission="standard match", quality="Position unknown",
                               territory_known=progress.territory_known,
                               territory_observed_at_s=self.observed_at, deliveries_inferred=progress.deliveries,
                               infrastructure_inferred=progress.buildings, collected=self.cargo_at_stop)
            self.delivery_inferred = progress.deliveries > 0
            self.saved_progress = progress
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            self.saved_progress = None

    def save_progress(self):
        if self.checkpoint is None or self.mission is None:
            return
        mission = self.mission
        progress = {name: getattr(mission, name) for name in (
            "territory_known", "sources_seen", "source_observed", "source_status", "failed_observation",
            "bins", "buildings", "deliveries", "stability_visits",
        )}
        # Include the first grasp and the unverified release window. Only a
        # later verified stow clears the ambiguity.
        cargo = bool(mission.collected or mission.phase in (
            "grasp", "verify_grip", "release", "stow", "extend_drop", "carry", "carry_colony",
        )) and not mission.released
        value = json.dumps(dict(placement=self.placement, duration=self.match_duration, epoch=self.epoch,
                                observed_at=self.observed_at, uncertain_cargo=cargo, progress=progress))
        if value != self.checkpoint_value:
            temporary = self.checkpoint.with_suffix(".tmp")
            temporary.write_text(value)
            temporary.replace(self.checkpoint)
            self.checkpoint_value = value

    def ready_to_resume(self, sample):
        return self.resume_blocker(sample) is None

    def resume_blocker(self, sample):
        if self.rebooted_in_match and self.mission is None and self.saved_progress is None:
            return "No usable onboard match checkpoint. Reconcile at the field before continuing."
        if (self.state != "stopped" or (self.mission is None and self.saved_progress is None)
                or self.still_since is None):
            return "Waiting for a stopped mission and stationary evidence."
        if self.match_duration is not None and (self.completed or sample["time_s"] - self.epoch >= self.match_duration):
            return "The match is over."
        if sample["time_s"] - self.still_since < .16:
            return "Waiting for stationary evidence."
        if self.recovery == "in-place" and (self.mission is None or self.mission.phase == "fault"):
            return "A motion fault requires recovery at the surveyed pose."
        if self.recovery == "in-place":
            return None
        if self.cargo_at_stop is not None or resource_colour(sample["rgb"]) is not None:
            return "Cargo needs reconciliation before return recovery."
        if not sample["rack_stowed"]:
            return "The rack must be stowed before return recovery."
        return None

    def packet(self, seq, sample):
        previous = self.previous_sample
        self.previous_sample = sample
        if previous is not None:
            moving = (abs(sample["gyro_rad_s"][2]) > .045
                      or abs(sample["rack_m"] - previous["rack_m"]) > .0003
                      or max(abs(a - b) for a, b in zip(sample["wheel_rad"], previous["wheel_rad"])) > .008
                      or max(abs(a - b) for a, b in zip(sample["jaw_measured_rad"],
                                                      previous["jaw_measured_rad"])) > .008)
            if moving:
                self.still_since = None
            elif self.still_since is None:
                self.still_since = sample["time_s"]
        now = sample["time_s"]
        report = wire_precision({key: self.report[key] for key in REPORT_FIELDS if key in self.report})
        readings = wire_precision(sample)
        readings["time_s"] = now
        packet = dict(v=1, kind="telemetry", seq=seq, state=self.state, sample=readings,
                    start_profile=self.placement,
                    supervision=dict(boot=self.boot, firmware=FIRMWARE, recovery=self.recovery,
                                     can_locate=self.can_locate,
                                     locate_mode=self.locate_mode, ack=self.last_ack, stationary=self.still_since is not None
                                     and now - self.still_since >= .16,
                                     resume_ready=self.ready_to_resume(sample), stop_reason=self.stop_reason[:180] if self.stop_reason else None,
                                     resume_blocker=self.resume_blocker(sample) if self.state == "stopped" else None,
                                     completed=self.completed, delivery_inferred=self.delivery_inferred,
                                     duration_s=self.match_duration, power_recovery=self.rebooted_in_match,
                                     initial_stability=self.stability,
                                     elapsed_s=0 if self.epoch is None else now - self.epoch,
                                     report=report))
        # Keep the stop state and match evidence in full. Detailed motion
        # diagnostics may be absent on a crowded frame.
        for optional in ("turn", "decision", "wheel_rad_s", "rack_speed_m_s", "jaw_speed_rad_s"):
            if len(json.dumps(packet, separators=(",", ":"), allow_nan=False).encode("ascii")) < MAX_FRAME:
                break
            report.pop(optional, None)
        return packet

    def stop(self, reason):
        if self.state != "stopped":
            self.devices.hold()
            self.state = "stopped"
            self.stop_reason = reason
            self.cargo_at_stop = self.report.get("collected")
            if self.match_duration and self.recovery == "return" and not self.completed:
                # A maintainer can lift the chassis without turning either wheel.
                for field in ("heading_deg", "position_reference", "x_allowance_m"):
                    self.report.pop(field, None)
                self.report.update(estimate_m=None, station=None, target_station=None,
                                   quality="Position unknown")
            self.still_since = None

    def start_mission(self, now, *, recovery=False):
        if self.match_duration is None:
            self.mission = SelfTest(self.placement, SPEED_MULTIPLIER)
            self.mission.recover_only = recovery and self.completed
        else:
            from .match import MatchMission

            remaining = self.match_duration - (now - self.epoch)
            self.mission = MatchMission(self.placement, remaining, progress=self.mission or self.saved_progress,
                                        layout=self.layout, stability=self.stability, clock_offset=now - self.epoch)
        self.mission_epoch = now
        self.recovery_reference = None
        self.search = None
        self.observation_sample = None
        if recovery:
            self.deposit_entry = {}

    def supervise(self, command, seq, sample):
        validate_command(command, seq, supervision=True)
        if command.get("boot") != self.boot:
            raise ValueError("Command addressed to a different endpoint boot")
        now = sample["time_s"]
        action = command["action"]
        if action == "stop":
            self.stop("Governor emergency stop")
        elif action == "start" and self.state == "idle" and sample["rack_stowed"]:
            self.epoch = now
            self.start_mission(now)
            self.state = "running"
        elif (action == "resume" and self.ready_to_resume(sample)
              and (not command.get("locate") or self.can_locate)):
            if self.recovery == "return":
                self.start_mission(now, recovery=True)
                if command.get("locate"):
                    from .relocalization import BorderSearch, StationSearch

                    if self.locate_mode == "border":
                        self.search = BorderSearch(self.placement)
                    else:
                        self.search = StationSearch(self.placement, match=False)
            else:
                # Freeze maneuver timers while stopped, while match time continues.
                self.mission_epoch = now - self.mission.mission_time
                self.mission.mission_time = None
                self.mission.wheel_m = [angle * WHEEL_RADIUS_M for angle in sample["wheel_rad"]]
            self.state = "running"
            self.stop_reason = None
            self.rebooted_in_match = False
        self.last_ack = [seq, action, self.state, now]

    def step(self, sample):
        if self.state != "running":
            return
        if self.match_duration and sample["time_s"] - self.epoch >= self.match_duration:
            self.completed = True
            self.stop("Match time elapsed")
            return
        relative = dict(sample, time_s=sample["time_s"] - self.mission_epoch)
        if self.search is not None:
            search = self.search
            self.report = search.step(relative)
            if self.match_duration:
                self.report.update(deliveries_inferred=self.mission.deliveries,
                                   infrastructure_inferred=self.mission.buildings,
                                   territory_known=self.mission.territory_known,
                                   territory_observed_at_s=self.observed_at)
            if search.phase == "fault":
                self.stop(search.fault_reason)
                return
            if search.phase == "located":
                # Restart the y-first approach from the measured x, with a fresh
                # wheel baseline. Match time and accounting use the original epoch.
                self.mission.x, self.mission.y, self.mission.heading = search.x, search.y, search.heading
                self.mission.phase = "stage_source" if self.match_duration else "seek_stripe"
                self.mission.stripe_locked = search.stripe_locked
                self.mission.yaw_bias = search.yaw_bias
                self.recovery_reference = self.report["position_reference"]
                if self.match_duration:
                    self.mission.landmark = self.recovery_reference
                    self.mission.reference_error = .018
                    self.mission.plan_source()
                self.mission_epoch = sample["time_s"]
                if self.match_duration:
                    self.mission.clock_offset = self.mission_epoch - self.epoch
                    self.mission.deadline = self.match_duration - self.mission.clock_offset
                self.search = None
            drive = dict(self.report, v=1, kind="command", seq=0, action="drive")
            validate_command(drive, 0)
            self.devices.drive(drive)
            return
        command = self.mission.step(relative)
        if self.recovery_reference:
            command["position_reference"] = self.recovery_reference
            if command.get("quality") == "Placement and odometry":
                command["quality"] = "Recovered landmark and odometry"
        if self.mission.phase == "fault":
            self.report = command
            self.stop(command["fault_reason"])
            return
        if self.match_duration:
            mission = self.mission
            pose = (mission.x, mission.y, cos(mission.heading), sin(mission.heading))
            parts = [footprint(pose, bounds) for bounds in CHASSIS_FOOTPRINTS]
            tip = gripper_point(mission.x, mission.y, mission.heading, max(sample["rack_m"], command["rack_m"]))
            parts.append(footprint((*tip, 1, 0), (-.04, .04, -.04, .04)))
            points = [point for part in parts for point in part]
            elapsed = sample["time_s"] - self.epoch
            contact = [f"D{index}" for index, x in enumerate(SOURCES, 1)
                       if any(overlaps(part, footprint((x, 0, 1, 0), (-.1, .1, -.1, .1))) for part in parts)]
            self.deposit_entry = {name: self.deposit_entry.get(name, elapsed) for name in contact}
            command["dwell"] = {name: round(elapsed - when, 2) for name, when in self.deposit_entry.items()}
            command["position_reference"] = (mission.landmark or
                                             ("surveyed placement + stripe" if mission.stripe_locked else "surveyed placement"))
            if any(abs(x) + mission.x_allowance >= .64 or y + .012 >= .54 or y - .012 <= -.195
                   for x, y in points):
                self.report = command
                self.stop("Estimated footprint is too close to the territory boundary")
                return
        drive = dict(command, v=1, kind="command", seq=0, action="drive")
        validate_command(drive, 0)
        if self.match_duration:
            observed = command.get("territory_observed_at_s")
            if observed is not None and observed != self.observation_sample:
                self.observation_sample = observed
                self.observed_at = observed + self.mission_epoch - self.epoch
            command["territory_observed_at_s"] = self.observed_at
        self.delivery_inferred |= command["released"]
        self.completed |= self.match_duration is None and command["phase"] == "hold"
        self.report = command
        self.save_progress()
        self.devices.drive(drive)

    def exchange(self, stream, seq, sample):
        try:
            stream.send(self.packet(seq, sample))
            self.supervise(stream.receive(COMMAND_TIMEOUT), seq, sample)
            self.step(sample)
        except (OSError, ValueError, EOFError) as error:
            if self.state == "running":
                self.stop(f"Watchdog: {error}")
            raise
