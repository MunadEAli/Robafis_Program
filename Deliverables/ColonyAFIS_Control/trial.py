"""Run repeatable Webots trials or a traced standard match on the rules engine."""
import argparse
import json
import math
import os
from pathlib import Path
import random
import re
import shutil
import socket
import subprocess
import sys
import tempfile
from threading import Event, Thread
from time import monotonic, sleep

from colony.arena import LINE_Y, STATIONS, STATION_Y, footprint, overlaps, robot_footprints
from colony.host import Governor, run_transport
from colony.navigation import STARTS
from colony.protocol import PORT, telemetry, validate_command

ROOT = Path(__file__).resolve().parent
PROJECT = Path(os.environ.get("ROBAFIS_ROOT", ROOT.parents[1]))
WEBOTS_APP = "/Applications/Webots R2025b.app"
FAILURES = {"station-boundary", "missing-cube", "stale-telemetry", "wrong-zone", "wrong-colour",
            "occupied", "empty-grip", "release-sensor", "lost-line", "link-loss", "estop-pickup", "estop-motion"}
LOCATION_CASES = {"find-position", "find-position-ambiguous"}
SUPERVISED = LOCATION_CASES | {"supervised", "match", "resume-return", "resume-carry", "supervised-link-loss", "supervised-stop-extend",
              "supervised-stop-grasp", "supervised-stop-pivot"}


class TrialGovernor(Governor):
    def __init__(self, args, workspace):
        super().__init__(reload_navigation=True, mission=args.placement,
                         destination="INDUSTRY" if args.case == "industry" else "HABITAT",
                         observe_after=args.case.startswith("observation-"),
                         supervised=args.case in SUPERVISED)
        self.case = args.case
        self.on_stripe = args.return_on_stripe
        self.find_on_return = args.find_on_return or args.case in LOCATION_CASES
        self.return_x = args.return_x_mm / 1000
        self.location_evidence = {}
        self.workspace = workspace
        self.return_seed = args.seed
        self.random = random.Random(args.seed)
        self.perturb = args.perturb
        self.encoder_scale = self.random.uniform(.994, 1.006) if self.perturb else 1
        self.interrupted = False
        self.trace = []
        self.last_phase = None
        self.referee_change = referee_check() if self.observe_after else None
        self.indicator_changed = False
        self.stop_request = None
        self.stop_ack = None
        self.stationary = None
        self.resume_pose = None
        self.recovered = False
        self.stop_host_time = None
        self.stationary_host_seconds = None
        self.rehearse_return = args.rehearse_return
        self.retained_deliveries = None
        self.power_phase = args.power_loss
        self.power = {}

    def return_robot(self):
        if self.find_on_return:
            side = -1 if self.mission.startswith("south") else 1
            y = LINE_Y if self.on_stripe else .405
            yaw = (math.pi if side == 1 else 0.) if self.on_stripe else -side * math.pi / 2
            x = self.return_x
            if self.perturb:
                rng = random.Random(self.return_seed)
                x += rng.uniform(-.005, .005)
                y += rng.uniform(-.002, .002)
                yaw += math.radians(rng.uniform(-2.5, 2.5))
            # Only the observer consumes this file. The endpoint gets the Resume request.
            (self.workspace / "test-return.json").write_text(json.dumps([side * x, side * y, yaw]))
        (self.workspace / "return-to-start").touch()

    def disconnected(self, reason):
        super().disconnected(reason)
        if self.power and "offline_request_s" not in self.power:
            self.stop()
            self.power["offline_request_s"] = self.status.sample["time_s"]
            self.power["offline_request_logged"] = any("Emergency stop requested" in event
                                                       for _, event in self.event_history())

    def respond(self, packet):
        phase = self.status.phase
        supervised = packet.get("supervision")
        if supervised:
            now = packet["sample"]["time_s"]
            triggers = {"resume-return": "hold", "resume-carry": "carry",
                        "supervised-link-loss": "carry", "supervised-stop-pivot": "face_source",
                        "supervised-stop-extend": "extend", "supervised-stop-grasp": "grasp"}
            report = supervised["report"]
            if self.case in LOCATION_CASES:
                triggers[self.case] = "scan"
            if self.find_on_return and self.recovered and report.get("mission") == "position recovery":
                evidence = self.location_evidence
                evidence["max_rack_m"] = max(evidence.get("max_rack_m", 0), abs(packet["sample"]["rack_m"]))
                evidence["max_requested_rack_m"] = max(evidence.get("max_requested_rack_m", 0), report.get("rack_m", 0))
                if report.get("station") and "station" not in evidence:
                    evidence.update(station=report["station"], time_s=now, estimate_m=report["estimate_m"],
                                    heading_deg=report["heading_deg"])
                elif not evidence.get("station") and report.get("estimate_m"):
                    evidence["premature_pose"] = True
            if self.power_phase and not self.power:
                phase_to_cut = {"drive": "observe_approach", "carry": "carry_colony", "release": "release"}
                if (report.get("phase") == phase_to_cut[self.power_phase]
                        and (self.power_phase != "drive" or report.get("deliveries_inferred") == 1)):
                    self.power = dict(cut_s=now, old_boot=supervised["boot"],
                                      prior_deliveries=report.get("deliveries_inferred", 0))
                    (self.workspace / "power-cut").touch()
            if self.power and supervised["boot"] != self.power["old_boot"]:
                self.power.setdefault("new_boot", supervised["boot"])
                self.power.setdefault("reconnected_s", now)
                self.power.setdefault("first_state", packet["state"])
                if supervised["stationary"]:
                    self.power.setdefault("stationary_s", now)
                    if packet["state"] == "stopped":
                        self.power["last_blocker"] = supervised.get("resume_blocker")
                        if "Cargo needs reconciliation" in (self.power["last_blocker"] or ""):
                            self.power["cargo_hold"] = True
                    if self.power_phase == "drive" and not self.recovered:
                        if self.resume_pose is None:
                            self.resume_pose = now
                            self.return_robot()
                        elif ((self.workspace / "return-complete").exists() and now >= self.resume_pose + .32
                              and self.resume(locate=self.find_on_return)):
                            self.recovered = True
                            self.power["resume_s"] = now
                if packet["state"] == "running":
                    self.power.setdefault("first_running_s", now)
                    if report.get("deliveries_inferred") is not None:
                        self.power.setdefault("retained_deliveries", report["deliveries_inferred"])
            practice_return = (self.rehearse_return and report.get("phase") == "observe_approach"
                               and report.get("deliveries_inferred") == 1 and packet["sample"]["rack_stowed"])
            if not self.interrupted and (phase == triggers.get(self.case) or practice_return):
                self.interrupted = True
                self.stop_request = now
                self.stop_host_time = monotonic()
                if self.case == "supervised-link-loss":
                    raise EOFError("Trial disconnected the supervised endpoint")
                self.stop()
            if self.interrupted and packet["state"] == "stopped" and not self.recovered:
                if self.stop_ack is None:
                    self.stop_ack = now
                if supervised["stationary"] and self.stationary is None:
                    self.stationary = now
                    self.stationary_host_seconds = monotonic() - self.stop_host_time
                if self.stationary is not None and now >= self.stationary + .32:
                    if (self.case in LOCATION_CASES or self.case == "resume-return" or self.rehearse_return) and self.resume_pose is None:
                        self.resume_pose = now
                        self.return_robot()
                    if ((self.case == "resume-carry" or self.resume_pose is not None
                         and (self.workspace / "return-complete").exists() and now >= self.resume_pose + .32)
                            and self.resume(locate=self.case in LOCATION_CASES)):
                        self.recovered = True
            if self.recovered and self.retained_deliveries is None and report.get("phase") == "settle":
                self.retained_deliveries = report.get("deliveries_inferred")
        if self.case == "link-loss" and phase == "carry" and not self.interrupted:
            self.interrupted = True
            raise EOFError("Trial interrupted the robot connection")
        if self.case == "empty-grip" and phase == "grasp":
            (self.workspace / "drop").touch()
        if not self.interrupted and (
                (self.case == "estop-motion" and phase == "carry")
                or (self.case == "estop-pickup" and phase == "extend")):
            self.interrupted = True
            self.stop()
        if self.observe_after and phase == "carry" and not self.indicator_changed:
            self.indicator_changed = True
            (self.workspace / "indicator-change").touch()
        sample = packet["sample"]
        if self.case == "stale-telemetry" and phase == "carry" and not self.interrupted:
            self.interrupted = True
            sample["time_s"] += .25
        if self.perturb:
            sample["wheel_rad"] = [self.encoder_scale * value for value in sample["wheel_rad"]]
            sample["gyro_rad_s"][2] += self.random.gauss(0, .002)
        if self.case == "lost-line" and phase == "carry":
            sample["line_offset_m"] = None
        if self.case == "release-sensor" and phase == "stow":
            sample["rgb"] = [15, 25, 160]
        reply = super().respond(packet)
        if self.case.startswith("observation-") and reply.get("territory_known") is not None:
            assert self.status.phase in ("observe_stow", "hold")
        report = self.status.command
        if self.status.phase != self.last_phase:
            self.last_phase = self.status.phase
            self.trace.append({"time_s": sample["time_s"], "phase": self.status.phase,
                                "robot_state": packet["state"], "fault": self.status.fault_reason,
                                "estimate_m": report.get("estimate_m"), "rgb": sample["rgb"],
                                "line_offset_m": sample["line_offset_m"],
                                "candidate": report.get("candidate"), "resource": report.get("detected"),
                                "target_station": report.get("target_station"), "turn": report.get("turn"),
                                "width_m": report.get("apparent_width_m"), "quality": report.get("quality")})
        return reply


def world_for(args, directory, port, visual=False):
    for name in ("colony", "controllers"):
        shutil.copytree(ROOT / name, directory / name, ignore=shutil.ignore_patterns("__pycache__"))
    (directory / "worlds").mkdir()
    shutil.copytree(ROOT / "worlds/textures", directory / "worlds/textures")
    world = (ROOT / "worlds/self_test.wbt").read_text()
    if args.power_loss:
        for side in ("left", "right"):
            encoder = f'PositionSensor {{ name "{side} encoder" }}'
            world = world.replace(encoder, encoder + f' Brake {{ name "{side} coast damping" }}')
        # Passive friction and travel stops are model assumptions for an
        # unpowered mechanism. Motor torque remains disabled during the outage.
        world = world.replace("axis 0 -1 0 minStop 0 maxStop .095",
                              "axis 0 -1 0 minStop 0 maxStop .095 staticFriction 1")
        for sign in (-1, 1):
            x = "-0.019" if sign == -1 else "0.019"
            limits = "-.35 .1" if sign == -1 else "-.1 .35"
            low, high = limits.split()
            anchor = f"axis 0 0 1 anchor {x} -.05 0"
            world = world.replace(anchor, f"{anchor} minStop {low} maxStop {high} staticFriction .005")
    if args.wide_track:
        # Test the inferred symmetric 226 mm outside span. Keep the default
        # track pending a measurement across both mounted wheels.
        world = re.sub(r"(?<=0 )(-?)0\.077(?= 0\.032)", r"\g<1>0.105", world)
        arena = directory / "colony/arena.py"
        arena.write_text(arena.read_text().replace("TRACK_WIDTH_M = .154", "TRACK_WIDTH_M = .210"))
    x, y, heading = STARTS[args.placement]
    if args.entry_offset_mm:
        y += args.entry_offset_mm / 1000
    actuator_scale = 1.0
    traction = 1.0
    if args.perturb:
        rng = random.Random(args.seed)
        x += rng.uniform(-.002, .002)
        y += rng.uniform(-.002, .002)
        heading += rng.uniform(-.004, .004)
        actuator_scale = rng.uniform(.90, .98)
        traction = rng.uniform(.65, .85)
        world = world.replace('contactProperties [', 'contactProperties [ ContactProperties '
                              f'{{ material1 "trial tire" material2 "floor" coulombFriction [{traction:.5f}] }}', 1)
        for side in ("left", "right"):
            world = world.replace(f'name "{side} wheel"', f'name "{side} wheel"\n        contactMaterial "trial tire"')
    offsets = [x - STARTS[args.placement][0], y - STARTS[args.placement][1],
               math.degrees(heading - STARTS[args.placement][2])]
    if args.placement.startswith("south"):
        x, y, heading = -x, -y, heading + 3.141592653589793
        world = world.replace("translation .45 .375 .015", "translation -.45 -.375 .015")
    if args.case.startswith("observation-"):
        indicator = "DEF INDICATOR Solid { translation .45 .375 .015"
        world = world.replace("appearance PBRAppearance { baseColor .03 .85 .05",
                              "appearance DEF STATUS_COLOR PBRAppearance { baseColor .03 .85 .05")
        if args.case == "observation-vertical":
            world = world.replace(indicator, "DEF INDICATOR Solid { translation .45 .375 .074")
            world = world.replace("baseColor .03 .85 .05 roughness .7 metalness 0 } geometry Box { size .03 .03 .03 }",
                                  "baseColor .03 .85 .05 roughness .7 metalness 0 } geometry Box { size .105 .001 .148 }")
        else:
            world = world.replace(indicator, "DEF INDICATOR Solid { translation .45 .375 .0007")
            world = world.replace("baseColor .03 .85 .05 roughness .7 metalness 0 } geometry Box { size .03 .03 .03 }",
                                  "baseColor .03 .85 .05 roughness .7 metalness 0 } geometry Box { size .15 .15 .001 }")
        world = world.replace("boundingObject Box { size .03 .03 .03 } }\n", "}\n")
        if args.placement == "south":
            world = world.replace("translation .45 .375 ", "translation -.45 -.375 ")
    if args.case == "occupied":
        world += ('\nSolid { translation 0 0 .025 children [Shape { appearance PBRAppearance '
                  '{ baseColor .20 .16 .16 roughness 1 } geometry Box { size .19 .14 .05 } }] '
                  'boundingObject Box { size .19 .14 .05 } }\n')
    target_x = {"wrong-zone": -.18, "station-boundary": .098, "missing-cube": -.60}.get(args.case, 0)
    if target_x:
        world = world.replace("DEF TARGET Solid { translation 0 0 0.015",
                              f"DEF TARGET Solid {{ translation {target_x} 0 0.015")
    if args.case == "wrong-colour":
        world = world.replace("0.025 0.12 0.9", ".9 .025 .025", 1)
    world, count = re.subn(r'(DEF CHASSIS Robot \{\s*)translation [^\n]+\s+rotation [^\n]+',
                           lambda match: match[1] + f"translation {x} {y} .0005\n  rotation 0 0 1 {heading}", world)
    if count != 1:
        raise ValueError("Expected one chassis start pose in the self-test world.")
    world = world.replace('controllerArgs ["8765" "y-first"]',
                          f'controllerArgs ["{port}" "{args.placement}" "{actuator_scale:.6f}"'
                          + (' "supervised" "in-place"' if args.case == "resume-carry"
                             else f' "supervised" "return" "{args.duration}"' if args.case == "match"
                             else ' "supervised" "return"' if args.case in SUPERVISED else '') + ']')
    if args.case == "match":
        world = match_world(args, directory, world)
    if not visual or args.case == "match":
        world += '\nRobot { supervisor TRUE controller "trial_observer" }\n'
    path = directory / "worlds/trial.wbt"
    path.write_text(world)
    return path, {"actuator_scale": actuator_scale, "tire_friction": traction,
                  "start_offset_m_deg": offsets, "outside_tyre_span_m": .226 if args.wide_track else .170}


def match_world(args, directory, world):
    shutil.copyfile(PROJECT / "robafis/core/rules.py", directory / "colony/match_rules.py")
    colours = {"WATER": ".025 .12 .9", "ENERGY": ".95 .85 .025", "MATERIAL": ".90 .025 .025"}
    rng = random.Random(args.seed)
    layout = args.layout.split(",") if args.layout else rng.sample(list(colours), 3)
    if len(layout) != 3 or any(resource not in colours for resource in layout):
        raise ValueError("Use three deposit types from WATER, ENERGY and MATERIAL.")
    settings = dict(duration=args.duration, stability=args.stability if args.stability is not None
                    else rng.randint(40, 100), layout=layout, placement=args.placement, visual=bool(args.visual_directory))
    if args.border_d2:
        settings["border_d2"] = args.border_d2
    (directory / "match-settings.json").write_text(json.dumps(settings))
    cube = re.search(r"^DEF TARGET Solid .*", world, re.MULTILINE)[0]
    cubes = [cube.replace("DEF TARGET", f"DEF CUBE_{i}").replace('name "resource 0"', f'name "cube {i}"')
             .replace("translation 0 0", f"translation {x} 0").replace("0.025 0.12 0.9", colours[resource])
             for i, (x, resource) in enumerate(zip((-.35, 0, .35), layout))]
    if args.find_on_return:
        side = -1 if args.placement.startswith("south") else 1
        for index, dx in enumerate((-.018, .018)):
            x, y = side * (STATIONS["INDUSTRY"] + dx), side * .375
            cubes.append(cube.replace("DEF TARGET", f"DEF INDUSTRY_LOAD_{index}")
                         .replace('name "resource 0"', f'name "previous industry delivery {index}"')
                         .replace("translation 0 0", f"translation {x} {y}"))
    start, _, after = world.partition("DEF CHASSIS Robot")
    chassis, _, _ = after.partition("DEF INDICATOR")
    opponent = chassis
    opposite = "y-first" if args.placement.startswith("south") else "south-y-first"
    x, y, heading = STARTS[opposite]
    if opposite.startswith("south"):
        x, y, heading = -x, -y, heading + math.pi
    opponent = re.sub(r"translation [^\n]+\s+rotation [^\n]+",
                      f"translation {x} {y} .0005\n  rotation 0 0 1 {heading}", opponent, count=1)
    opponent = re.sub(r"controllerArgs \[[^\n]+\]",
                      f'controllerArgs ["0" "{opposite}" "1.0" "opponent" "return" "{args.duration}"]', opponent)
    def initial_information(source, placement):
        hints = {}
        if args.known_layout:
            hints["layout"] = layout[::-1] if placement.startswith("south") else layout
        if args.known_stability:
            hints["stability"] = settings["stability"]
        if hints:
            encoded = json.dumps(json.dumps(hints, separators=(",", ":")))
            source = re.sub(r'(controllerArgs \[[^\n]+)\]', lambda match: f"{match[1]} {encoded}]", source)
        return source

    chassis = initial_information(chassis, args.placement)
    opponent = initial_information(opponent, opposite)
    opponent = opponent.replace('name "ColonyAFIS provisional chassis"', 'name "ColonyAFIS opponent"')
    for definition in ("CARRIAGE", "LEFT_PAD", "RIGHT_PAD"):
        opponent = opponent.replace(f"DEF {definition}", f"DEF OP_{definition}")
    indicators = [f'Pose {{ translation {side * .45} {side * .375} .0007 children [ Shape {{'
                  f' appearance DEF {name}_STATUS PBRAppearance {{ baseColor .03 .85 .05 roughness .7 metalness 0 }}'
                  ' geometry Box { size .148 .105 .001 } } ] }'
                  for name, side in (("NORTH", 1), ("SOUTH", -1))]
    return (start.replace(cube, "\n".join(cubes)) + "DEF CHASSIS Robot" + chassis
            + "DEF OPPONENT Robot" + opponent + "\n".join(indicators) + "\n")


def touches_deposit(points, x):
    return overlaps(points, footprint((x, 0, 1, 0), (-.10, .10, -.10, .10)))


def measure(path, destination, placement, events, *, wide_track=False):
    def observed_footprints(chassis, mechanism, side=1):
        parts = robot_footprints(chassis, mechanism, side)
        if wide_track:
            for index, bounds in enumerate(((-.032, .032, .097, .113), (-.032, .032, -.113, -.097)), 1):
                parts[index] = footprint(chassis, bounds, side)
        return parts

    side = -1 if placement.startswith("south") else 1
    centre = STATIONS[destination]
    entered_at = {}
    longest = 0.0
    min_margin = float("inf")
    min_opponent = float("inf")
    overlap = None
    grey_margin = None
    start_margin = float("inf")
    phase_samples = {event["phase"]: event for event in events if event["estimate_m"]}
    errors = {}
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            t = row["time_s"]
            parts = observed_footprints(row["robot"], row["mechanism"], side)
            cx, cy, cz = row["cube"]
            cx, cy = side * cx, side * cy
            jaw_centres = row["mechanism"][1:]
            if all(math.hypot(side * q[0] - cx, side * q[1] - cy) < .08 for q in jaw_centres):
                # The 21.3 mm half-width covers any orientation of a 30 mm cube.
                parts.append(footprint([cx, cy, 1, 0], (-.0213, .0213, -.0213, .0213), 1))
            if grey_margin is None:
                grey_margin = min(b - LINE_Y - .005 for part in parts for _, b in part)
            settle = phase_samples["settle"]["time_s"]
            if settle - .0001 <= t <= settle + .70:
                start_margin = min(start_margin, *(b - LINE_Y - .005 for part in parts for _, b in part))
            for phase in ("grasp", "release"):
                event = phase_samples.get(phase)
                if event and phase not in errors and t >= event["time_s"] - .0001:
                    true_x, true_y, _, _ = row["robot"]
                    est_x, est_y = event["estimate_m"]
                    errors[phase] = round(math.hypot(est_x - side * true_x, est_y - side * true_y), 4)
            min_margin = min(min_margin, *(min(.64 - abs(a), .54 - abs(b)) for part in parts for a, b in part))
            min_opponent = min(min_opponent, *(b + .195 for part in parts for _, b in part))
            active = [x for x in (-.35, 0, .35) if any(touches_deposit(part, x) for part in parts)]
            if overlap is None and len(active) > 1:
                overlap = {"time_s": round(t, 3), "pose": row["robot"], "deposits_x_m": active}
            entered_at = {x: entered_at.get(x, t) for x in active}
            longest = max(longest, *(t - at for at in entered_at.values()), 0)
    inside = abs(cx - centre) <= .05 and abs(cy - STATION_Y) <= .05 and .01 <= cz <= .023
    return {"cube_inside_destination": inside, "cube_left_middle_deposit": abs(cy) > .115,
            "approximate_deposit_dwell_s": round(longest, 3),
            "footprint_margin_to_outline_m": round(min_margin, 4),
            "footprint_margin_to_opponent_m": round(min_opponent, 4),
            "simultaneous_deposit_contact": overlap is not None, "first_overlap": overlap,
            "first_physics_sample_clearance_to_stripe_m": round(grey_margin, 4),
            "at_start_clearance_m": round(start_margin, 4),
            "axle_estimate_error_at_pickup_m": errors.get("grasp"),
            "axle_estimate_error_at_release_m": errors.get("release")}


def check_border_recovery(args, directory, governor):
    found = dict(governor.location_evidence)
    governor.power["location"] = found
    if found.get("station") != "Outer border":
        return False

    rows = [json.loads(line) for line in (directory / "motion.jsonl").read_text().splitlines()]
    row = min(rows, key=lambda frame: abs(frame["time_s"] - found["time_s"]))
    side = -1 if args.placement.startswith("south") else 1
    found["error_m"] = math.dist(found["estimate_m"], [side * value for value in row["robot"][:2]])
    found["minimum_axle_distance_to_border_m"] = min(
        .64 + side * frame["robot"][0] for frame in rows
        if governor.power["resume_s"] <= frame["time_s"] <= row["time_s"])
    found["industry_cube_motion_m"] = max(
        math.dist(before, after) for frame in rows if frame["time_s"] <= row["time_s"]
        for before, after in zip(rows[0]["loads"], frame["loads"]))
    found["d2_setup"] = args.border_d2
    if args.border_d2:
        found["d2_observed"] = json.loads((directory / "test-d2.json").read_text())
        if found["d2_observed"] != args.border_d2:
            return False
    return (found["max_rack_m"] < .002 and found["max_requested_rack_m"] == 0
            and not found.get("premature_pose") and found["error_m"] < .01
            and found["industry_cube_motion_m"] < .001 and found["minimum_axle_distance_to_border_m"] > .08)


def webots(args):
    with tempfile.TemporaryDirectory(prefix="colonyafis-trial-") as temp:
        directory = Path(temp)
        with socket.socket() as spare:
            spare.bind(("127.0.0.1", 0))
            port = spare.getsockname()[1]
        world, world_settings = world_for(args, directory, port)
        governor, closing = TrialGovernor(args, directory), Event()
        recording = args.capture.open("x", buffering=1) if args.capture else None
        worker = Thread(target=run_transport, args=(governor, ("127.0.0.1", port), None, None, closing, recording), daemon=True)
        worker.start()
        started = None
        try:
            subprocess.run(["/usr/bin/open", "-n", "-a", WEBOTS_APP, "--stdout", str(directory / "webots.log"),
                            "--stderr", str(directory / "webots-errors.log"), "--args", "--batch",
                            "--mode=fast", str(world)], check=True)
            deadline = monotonic() + (max(180, args.duration * .5) if args.case == "match" else 75)
            while monotonic() < deadline:
                status, mode = governor.current()
                if args.border_d2 and governor.recovered:
                    power = governor.power
                    if governor.location_evidence.get("station") and status.phase in ("stage_source", "scan"):
                        passed = (power["first_state"] == "stopped" and power.get("offline_request_logged")
                                  and power.get("stationary_s") is not None
                                  and power.get("retained_deliveries") == power["prior_deliveries"]
                                  and check_border_recovery(args, directory, governor))
                        return dict(case="fixed-border recovery", placement=args.placement,
                                    handoff_phase=status.phase, power=power, **{"pass": bool(passed)})
                    if power.get("first_running_s") and status.robot_state == "stopped" and status.fault_reason:
                        return dict(case="fixed-border recovery", placement=args.placement,
                                    fault=status.fault_reason, power=power, **{"pass": False})
                result_path = directory / "match-result.json"
                if args.case == "match" and result_path.exists():
                    try:
                        result = json.loads(result_path.read_text())
                    except json.JSONDecodeError:
                        sleep(.01)
                        continue
                    audit = {}
                    for name in ("robot", "opponent"):
                        audit_path = directory / f"{name}-audit.jsonl"
                        if audit_path.exists():
                            audit[name] = [json.loads(line) for line in audit_path.read_text().splitlines()]
                    violations = [event for event in result["trace"] if event["event"] == "referee_stop"
                                  and event["reason"] not in ("Match time elapsed", "Territory collapsed")]
                    player_deliveries = sum(event["event"] == "resource_deposited" and event["player"] == 0
                                            for event in result["trace"])
                    completed = len(audit) == 2 and result["end_reason"] in ("time", "collapse")
                    terminal_reason = audit["robot"][-1]["reason"] if audit.get("robot") else status.fault_reason
                    maintenance = None
                    if args.rehearse_return:
                        maintenance = dict(request_s=governor.stop_request, confirmed_s=governor.stop_ack,
                                           stationary_s=governor.stationary, returned_s=governor.resume_pose,
                                           resumed=governor.recovered, retained_deliveries=governor.retained_deliveries)
                    recovery_passed = not args.rehearse_return or (
                        governor.recovered and governor.retained_deliveries == 1 and started is not None
                        and any(event.get("event") == "resource_deposited" and event.get("player") == 0
                                and event["time_s"] <= governor.stop_request - started for event in result["trace"])
                        and any(frame["phase"] == "stage_source" and frame["time_s"] > governor.resume_pose
                                for frame in audit.get("robot", [])))
                    power = governor.power
                    if args.power_loss:
                        common = (completed and power.get("offline_request_logged") and power.get("stationary_s")
                                  and power.get("first_state") == "stopped"
                                  and power.get("reconnected_s", 0) - power.get("cut_s", 0) >= 3.9)
                        if args.power_loss == "drive":
                            passed = (common and power.get("resume_s") is not None
                                      and power.get("first_running_s", -1) > power["resume_s"]
                                      and power.get("retained_deliveries") == power["prior_deliveries"])
                            if args.find_on_return:
                                handed_off = any(before["phase"] == "located" and after["phase"] == "stage_source"
                                                 and after["boot"] == power["new_boot"]
                                                 for before, after in zip(audit["robot"], audit["robot"][1:]))
                                passed = passed and handed_off and check_border_recovery(args, directory, governor)
                        else:
                            passed = (common and power.get("first_running_s") is None
                                      and power.get("cargo_hold"))
                        return dict(result, seed=args.seed, placement=args.placement, **world_settings,
                                    endpoint_fault=terminal_reason, rule_violations=violations, power=power,
                                    **{"pass": bool(passed)})
                    passed = (completed and not violations and player_deliveries >= 2
                              and bool(result["scores"][0]["buildings"])
                              and terminal_reason in ("Match time elapsed", "Territory collapsed")
                              and recovery_passed)
                    return dict(result, seed=args.seed, placement=args.placement, **world_settings,
                                endpoint_fault=terminal_reason,
                                rehearsal_completed=completed, rule_violations=violations,
                                maintenance=maintenance, recovery_passed=recovery_passed if args.rehearse_return else None,
                                trace=result["trace"] + [{"event": "controller_audit", **audit}],
                                **{"pass": passed})
                if status.sample:
                    now = status.sample["time_s"]
                    if started is None and now > 1.4 and governor.start():
                        started = now
                    if started is not None and args.case != "match":
                        if args.case in LOCATION_CASES:
                            if governor.recovered and (status.phase == "hold" or
                                    status.robot_state == "stopped" and governor.location_evidence):
                                break
                        elif args.case in ("resume-return", "resume-carry"):
                            if (governor.recovered and mode == "monitor" and status.phase == "hold"
                                    and governor.trace[-1]["time_s"] > governor.stationary):
                                break
                        elif args.case.startswith("supervised-"):
                            if governor.stationary is not None and now >= governor.stationary + .32:
                                break
                        elif status.phase == "hold" or status.robot_state == "stopped":
                            break
                sleep(.002)
            else:
                errors = directory / "webots-errors.log"
                detail = errors.read_text(errors="replace")[-2400:] if errors.exists() else ""
                raise RuntimeError(f"Trial did not finish, last link state was {governor.current()}\n{detail}")
            destination = governor.destination
            evidence = measure(directory / "motion.jsonl", destination, args.placement, governor.trace,
                               wide_track=args.wide_track)
            fault = next((event["fault"] for event in governor.trace if event["fault"]), None)
            if args.case in LOCATION_CASES:
                localized = governor.location_evidence
                relocation = json.loads((directory / "test-relocation.json").read_text())
                displacement = relocation["after"][0] - relocation["before"][0]
                if localized.get("station"):
                    with (directory / "motion.jsonl").open() as stream:
                        actual = min((json.loads(row) for row in stream),
                                     key=lambda row: abs(row["time_s"] - localized["time_s"]))["robot"]
                    side = -1 if args.placement.startswith("south") else 1
                    local_x, local_y = side * actual[0], side * actual[1]
                    # At the final border the sensor looks into the building just to its east.
                    actual_station = min(STATIONS, key=lambda name: abs(STATIONS[name] - (local_x - .106 + .070)))
                    actual_heading = math.atan2(side * actual[3], side * actual[2])
                    error = actual_heading - math.radians(localized["heading_deg"])
                    localized.update(actual_station=actual_station,
                                     heading_error_deg=round(abs(math.degrees(math.atan2(math.sin(error), math.cos(error)))), 2),
                                     error_m=round(math.dist([local_x, local_y], localized["estimate_m"]), 4))
                stowed = (localized.get("max_rack_m", 1) < .002 and localized.get("max_requested_rack_m") == 0
                          and not localized.get("premature_pose"))
                if args.case == "find-position-ambiguous":
                    passed = (stowed and "station" not in localized and status.robot_state == "stopped"
                              and "No complete mapped station pattern" in (status.fault_reason or "")
                              and not evidence["cube_left_middle_deposit"])
                else:
                    passed = (stowed and localized.get("station") and localized["station"] == localized["actual_station"]
                              and localized["error_m"] < .015 and localized["heading_error_deg"] < 3 and status.phase == "hold"
                              and evidence["footprint_margin_to_outline_m"] > 0
                              and evidence["footprint_margin_to_opponent_m"] > 0
                              and not evidence["simultaneous_deposit_contact"]
                              and evidence["cube_inside_destination"])
                side = -1 if args.placement.startswith("south") else 1
                passed = (passed and abs(displacement) > .05
                          and abs(side * relocation["after"][0] - args.return_x_mm / 1000) < .008)
                return dict(case=args.case, placement=args.placement, return_x_mm=args.return_x_mm, return_on_stripe=args.return_on_stripe,
                            along_stripe_shift_mm=round(displacement * 1000, 1),
                            perturbed=args.perturb, seed=args.seed, seconds=round(now - started, 3),
                            fault=status.fault_reason, location=localized,
                            evidence=evidence, trace=governor.trace, **{"pass": bool(passed)})
            if args.case.startswith("supervised-"):
                passed = (status.robot_state == "stopped" and mode == "stop"
                          and not evidence["cube_inside_destination"]
                          and governor.stationary - governor.stop_request < 3)
            elif args.case in FAILURES:
                passed = status.robot_state == "stopped" and mode == "stop" and not evidence["cube_inside_destination"]
                if args.case == "station-boundary":
                    passed &= bool(fault and "unambiguous" in fault)
                if args.case == "stale-telemetry":
                    passed &= bool(fault and "timestamps" in fault)
                if args.case == "release-sensor":
                    passed = status.robot_state == "stopped" and mode == "stop" and "after release" in (fault or "")
            else:
                passed = (status.phase == "hold" and evidence["cube_inside_destination"]
                          and evidence["cube_left_middle_deposit"] and now - started < 120
                          and evidence["approximate_deposit_dwell_s"] <= 20
                          and evidence["at_start_clearance_m"] > 0
                          and evidence["footprint_margin_to_outline_m"] > 0
                          and evidence["footprint_margin_to_opponent_m"] > 0
                          and not evidence["simultaneous_deposit_contact"])
            observed = status.command.get("territory_known")
            if args.case == "observation-horizontal":
                passed &= observed == "ALERT"
            if args.case == "observation-vertical":
                passed &= observed is None
            return {"case": args.case, "observed_territory": observed,
                    "supervision": ({"stop_requested_at_s": governor.stop_request,
                        "stop_confirmed_at_s": governor.stop_ack, "stationary_evidence_at_s": governor.stationary,
                        "wall_seconds_to_stationary_report": governor.stationary_host_seconds,
                        "resume_requested": governor.recovered,
                        "delivery_retained": status.supervision["delivery_inferred"],
                        "endpoint_boot": status.supervision["boot"]} if status.supervision else None),
                    "observed_at_s": status.command.get("territory_observed_at_s"),
                    "referee_opponent_extraction": (governor.referee_change or {}).get("opponent_extraction"), "placement": args.placement, "seed": args.seed,
                    "perturbations": args.perturb, "encoder_scale": governor.encoder_scale, **world_settings,
                    "target": destination, "pass": passed, "outcome": "fault" if fault else status.phase,
                    "seconds": round(now - started, 3), "final_cube_m": json.loads((directory/"truth.json").read_text())["cube"],
                    "evidence": evidence, "robot_state": status.robot_state, "fault": fault,
                    "line_acquired": any(event["phase"] == "scan" for event in governor.trace),
                    "turns": [event["turn"] for event in governor.trace
                              if event["phase"] in ("lane", "confirm_source_line", "confirm_drop_line", "fault")
                              and event["turn"]],
                    "source_detected": next((event["candidate"] for event in governor.trace if event["candidate"]), None),
                    "resource_detected": next((event["resource"] for event in governor.trace if event["resource"]), None),
                    "trace": governor.trace}
        finally:
            (directory / "finished").touch()
            sleep(.18)
            closing.set()
            worker.join(1)
            if recording is not None:
                recording.close()


def standard(args):
    from dataclasses import replace
    sys.path.insert(0, str(PROJECT))
    from robafis.core.rules import BONUSES, RESOURCES, prosperity
    from robafis.core.scoring import score
    from robafis.core.simulator import Simulator
    from robafis.core.state import new_game
    from robafis.core.timing import Config, Timing
    from robafis.planning import make_policy
    from robafis.opponent.policies import opponent_policy

    config = replace(Config.load(PROJECT / "config/simulation_config.json"), log_events=True)
    timing = Timing.load(PROJECT / "config/timing_config.json")
    seed = args.seed
    rng = random.Random(seed)
    stability = args.stability if args.stability is not None else rng.randint(40, 100)
    layout = args.layout.split(",") if args.layout else rng.sample(RESOURCES, 3)
    state = new_game(args.duration, stability, layout, known=args.known_stability,
                     identities_known=args.known_layout, capacity=config.carry_capacity)
    sim = Simulator(state, timing, config, seed)
    sim.run([make_policy(args.policy, seed=seed, timing=timing, config=config),
             opponent_policy("balanced", seed=seed+1, timing=timing, config=config)])
    scores = []
    for player, agent in enumerate(state.robots):
        points = sum(n * prosperity(b, state.territory_state) for b, n in agent.buildings.items())
        bonus = sum(BONUSES[b] for b in agent.bonuses)
        total = score(state, player)
        scores.append({"prosperity": points, "bonuses": bonus, "deductions": points + bonus - total,
                       "penalties": sorted(agent.penalties), "total": total})
    return {"case": "standard-strategy", "pass": state.ended, "policy": args.policy, "seed": seed, "initial_stability": stability,
            "layout": layout, "duration_s": args.duration, "end_reason": state.end_reason, "seconds": state.current_time,
            "final_stability": state.stability, "scores": scores,
            "verified_strategy_deposits": sum(e["event"] == "resource_deposited" for e in state.history),
            "trace": state.history}


def referee_check():
    """Drive a deterministic opponent and maintenance incident through the rules engine."""
    sys.path.insert(0, str(PROJECT))
    from robafis.core.actions import legal_actions
    from robafis.core.simulator import Simulator
    from robafis.core.state import new_game
    from robafis.core.timing import Timing

    state = new_game(360, 71, ["WATER", "ENERGY", "MATERIAL"], known=False, identities_known=False)
    sim = Simulator(state, Timing(stochastic=False), seed=2026)

    def complete(player, action):
        sim.start_batch({player: action})
        while state.robots[player].action:
            sim.advance()

    complete(0, "GO_TO_OBSERVATION")
    complete(0, "OBSERVE_TERRITORY")
    complete(0, "RETURN_TO_COLONY")
    complete(1, "GO_TO_DEPOSIT_2")
    complete(0, "GO_TO_DEPOSIT_2")
    assert state.deposits[1].occupied_by == 1 and state.robots[0].location == "NEAR_D2"
    complete(1, "COLLECT")
    assert state.stability == 69 and state.territory_state == "ALERT"
    assert sim.observation(0)["us"]["known_state"] == "STABLE"
    complete(1, "LEAVE_DEPOSIT")
    complete(0, "GO_TO_OBSERVATION")
    complete(0, "OBSERVE_TERRITORY")
    assert sim.observation(0)["us"]["known_state"] == "ALERT"
    sim.contact(sanction=30)
    assert state.robots[0].emergency_stop and state.robots[0].location == "COLONY"
    assert legal_actions(sim.observation(0)) == ["WAIT"]
    while "RESUME" not in legal_actions(sim.observation(0)):
        sim.advance()
    assert state.robots[0].emergency_stop
    complete(0, "RESUME")
    assert not state.robots[0].emergency_stop
    return {"case": "referee", "pass": True, "occupied_deposit_excluded": True,
            "opponent_extraction": "71 → 69", "last_observed_before_revisit": "STABLE",
            "observed_after_revisit": "ALERT", "explicit_resume_after_maintenance": True,
            "trace": state.history}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=["self-test", "industry", "standard", "referee", "link", "replay", "observation-horizontal",
                                        "observation-vertical", *sorted(FAILURES | SUPERVISED)])
    parser.add_argument("--placement", choices=STARTS)
    parser.add_argument("--entry-offset-mm", type=float, default=0, help="Unreported y offset for the y-first setup, ±25 mm")
    parser.add_argument("--find-on-return", action="store_true", help="Find position from the printed border after a drive power cut")
    parser.add_argument("--border-d2", choices=("empty", "shifted"), help="Change D2 at the recovery restart")
    parser.add_argument("--return-on-stripe", action="store_true",
                        help="Observer returns the robot along its stripe, rack toward its own colony")
    parser.add_argument("--return-x-mm", type=int, help="Observer-only lateral return in a find-position trial")
    parser.add_argument("--seed", type=int, default=2026)
    parser.add_argument("--stability", type=int, choices=range(40, 101), metavar="40..100")
    parser.add_argument("--duration", type=int, choices=range(360, 721), default=360, metavar="360..720")
    parser.add_argument("--layout", help="Resource types from west to east, comma separated")
    parser.add_argument("--known-stability", action="store_true")
    parser.add_argument("--known-layout", action="store_true")
    parser.add_argument("--policy", choices=("greedy", "rule"), default="greedy",
                        help="Policy for the strategy-only standard case")
    parser.add_argument("--rehearse-return", action="store_true", help="Practice the first match maintenance return")
    parser.add_argument("--wide-track", action="store_true", help="Exercise the photo-inferred 226 mm outside tyre span")
    parser.add_argument("--perturb", action="store_true")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--capture", type=Path, help="Record the automated Webots Governor session to new JSONL")
    parser.add_argument("--power-loss", choices=("drive", "carry", "release"),
                        help="Restart the Webots controller in a running match and rehearse battery recovery")
    parser.add_argument("--recording", type=Path, help="Governor JSONL file to inspect with replay")
    parser.add_argument("--port", type=int, default=PORT, help="Loopback port for generated visual worlds")
    parser.add_argument("--visual-directory", type=Path,
                        help="Write a Webots project for the selected starting placement")
    args = parser.parse_args()
    if args.find_on_return and (args.case != "match" or args.power_loss != "drive"):
        parser.error("--find-on-return requires match --power-loss drive")
    if args.find_on_return and args.return_on_stripe:
        parser.error("Fixed-border recovery starts on the grey side")
    if args.border_d2 and not args.find_on_return:
        parser.error("--border-d2 requires --find-on-return")
    if args.return_on_stripe and args.case not in LOCATION_CASES:
        parser.error("--return-on-stripe requires a find-position trial")
    if args.return_x_mm is not None:
        bounds = (-170, 270)
        if args.find_on_return:
            bounds = (-380, -340)
        if args.case not in LOCATION_CASES and not args.find_on_return:
            parser.error("--return-x-mm requires a find-position trial")
        if not bounds[0] <= args.return_x_mm <= bounds[1]:
            parser.error(f"--return-x-mm must be between {bounds[0]} and {bounds[1]} for this placement")
    if args.return_x_mm is None:
        if args.find_on_return:
            args.return_x_mm = -360
        else:
            args.return_x_mm = 100 if args.case == "find-position-ambiguous" else 210
    if args.power_loss and (args.case != "match" or args.visual_directory or args.rehearse_return):
        parser.error("--power-loss requires an automated match without --rehearse-return")
    if args.rehearse_return and (args.case != "match" or args.visual_directory):
        parser.error("--rehearse-return requires an automated match")
    if args.placement is None:
        args.placement = "y-first" if args.case == "self-test" or args.case in SUPERVISED else "west"
    if args.entry_offset_mm and (args.placement != "y-first" or not -25 <= args.entry_offset_mm <= 25):
        parser.error("--entry-offset-mm requires y-first and a value within ±25 mm")
    if args.visual_directory:
        if args.case not in {"self-test", "supervised", "resume-carry", "match"}:
            parser.error("--visual-directory requires self-test, supervised, resume-carry or match")
        args.visual_directory.mkdir()
        print(world_for(args, args.visual_directory, args.port, visual=True)[0])
        return
    if args.case == "standard":
        result = standard(args)
    elif args.case == "referee":
        result = referee_check()
    elif args.case == "link":
        from verification.link import link

        result = link()
    elif args.case == "replay":
        if args.recording is None:
            parser.error("replay requires --recording")
        result = replay(args.recording)
    else:
        result = webots(args)
    if args.output:
        args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({key: value for key, value in result.items() if key != "trace"}, indent=2))
    raise SystemExit(0 if result["pass"] else 1)


def replay(path):
    state = None
    trace = []
    events = []
    largest_frame = 0
    frames = 0
    with path.open() as recording:
        for line in recording:
            exchange = json.loads(line)
            if "event" in exchange:
                events.append(exchange)
                continue
            packet, command = exchange["telemetry"], exchange["command"]
            largest_frame = max(largest_frame, len(json.dumps(packet, separators=(",", ":")).encode("ascii")) + 1)
            sample = telemetry(packet)
            data = packet.get("supervision")
            validate_command(command, packet["seq"], allow_reset=True, supervision=data is not None)
            key = packet["state"], command["action"], (data or {}).get("report", command).get("phase")
            if key != state:
                trace.append(dict(time_s=sample["time_s"], state=key[0], action=key[1], phase=key[2]))
                state = key
            frames += 1
    return dict(case="replay", frames=frames, largest_telemetry_frame_bytes=largest_frame,
                transitions=trace, events=events, **{"pass": frames > 0})


if __name__ == "__main__":
    main()
