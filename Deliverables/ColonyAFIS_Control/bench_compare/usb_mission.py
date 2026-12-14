"""USB-supervised D2 delivery using the same mission as the December Webots robot."""

import json
import math
import time
import statistics
from contextlib import suppress
from datetime import datetime
from pathlib import Path
import sys
import serial
import megapi

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from colony.december import Delivery

IDENTITY = "COLONY_USB_DELIVERY,2,DC4B"

PROFILE = Path(__file__).with_name("delivery_profile.json")


def validated(profile):
    limits = {
        "wheel_radius_mm": (1, 100),
        "wheel_track_mm": (10, 300),
        "wheel_ticks_per_rev": (1, 10000),
        "rack_stroke_mm": (1, 150),
        "sonar_left_mm": (0, 200),
        "jaw_home_left_mm": (0, 200),
        "jaw_forward_mm": (1, 200),
        "sonar_to_jaws_forward_mm": (-200, 200),
        "rack_pwm_cap": (1, 180),
        "jaw_pwm_cap": (1, 120),
        "optical_to_jaws_mm": (0, 60),
        "sonar_max_mm": (100, 220),
        "colour_tolerance": (0.001, 50),
    }
    missing = []
    for key, (low, high) in limits.items():
        val = profile.get(key)
        if type(val) not in (int, float) or not low <= val <= high:
            missing.append(key)
    for key, low, high in (("rack_ticks_out", 40, 800), ("jaw_close_ms", 100, 2700),
                           ("jaw_open_ms", 100, 2700), ("rack_pwm_to_encoder_sign", 1, 1),
                           ("sonar_port", 6, 6)):
        v = profile.get(key)
        if type(v) is not int or not low <= v <= high:
            missing.append(key)
    if type(profile.get("gyro_z_sign")) is not int or profile["gyro_z_sign"] not in (-1, 1):
        missing.append("gyro_z_sign")
    for key in ("dc_jaws_4b_confirmed", "geometry_verified"):
        if profile.get(key) is not True:
            missing.append(key)
    v = profile.get("empty_rgb_over_clear")
    if not isinstance(v, list) or len(v) != 3 or not all(type(x) in (float, int) and 0 <= x <= 100 for x in v):
        missing.append("empty_rgb_over_clear")
    if type(profile.get("jaw_pwm_cap")) is not int:
        missing.append("jaw_pwm_cap (integer)")
    for k in ("left_ticks_per_rev","right_ticks_per_rev"):
        if k in profile and (type(profile[k]) not in (int,float) or not 1<=profile[k]<=10000):missing.append(k)
    if type(profile.get("wheel_dead_pwm",0)) is not int or not 0<=profile.get("wheel_dead_pwm",0)<=40:
        missing.append("wheel_dead_pwm")
    if missing:
        raise ValueError(
            "Confirm the mechanism and enter measured values in delivery_profile.json: "
            + ", ".join(missing)
        )
    return profile


def telemetry(line, *, strict=True):
    fields = line.split(",")
    if len(fields) != 17 or fields[0] != "S2":
        raise ValueError("Invalid mission telemetry: " + line)
    tick, left, right, rack, jaw_state, sonar, red, green, blue, clear, valid, armed, gz, gyro_ok, seq, kind = map(
        int, fields[1:]
    )
    if jaw_state not in range(6) or valid not in (0, 1, 2) or armed not in (0, 1) or kind not in range(4):
        raise ValueError("Invalid delivery hardware state.")
    if strict and valid == 0:
        raise ValueError("Fresh colour measurements unavailable.")
    return dict(tick=tick, left=left, right=right, rack=rack, jaw_state=jaw_state, sonar=sonar,
                ratios=[v / clear for v in (red, green, blue)] if valid == 1 and clear else [],
                armed=armed, gz=gz, gyro_ok=gyro_ok, colour_seq=seq, colour_status=valid, colour_kind=kind)


class MissionDrive:
    def __init__(self, p, initial, gains, gyro_bias):
        self.gyro_bias = gyro_bias
        self.gains = gains
        self.p, self.zero, self.previous = p, initial, initial
        self.radius = p["wheel_radius_mm"] / 1000
        self.track = p["wheel_track_mm"] / 1000
        self.stroke = p["rack_stroke_mm"] / 1000
        self.rad_per_tick = math.tau / p["wheel_ticks_per_rev"]
        self.scales=[math.tau/p.get(k,p["wheel_ticks_per_rev"]) for k in ("left_ticks_per_rev","right_ticks_per_rev")]
        self.mission = Delivery(
            wheel_radius=self.radius,
            track=self.track,
            stroke_limit=self.stroke,
            sonar_y=p["sonar_left_mm"] / 1000,
            grip_x=p["jaw_forward_mm"]/1000,
            grip_y=p["jaw_home_left_mm"] / 1000,
            sonar_to_jaws_x=p["sonar_to_jaws_forward_mm"] / 1000,
            timed_jaws=True, echo_max=p["sonar_max_mm"] / 1000, optical_to_jaws=p["optical_to_jaws_mm"] / 1000,
        )
        self.time = 0

    def colour(self, row):
        if row["colour_status"] != 1:
            return "Unknown"
        if row["colour_kind"]:
            return "Water" if row["colour_kind"] == 2 else "Other"
        ratio = row["ratios"]
        if ratio and math.dist(ratio, self.p["empty_rgb_over_clear"]) <= self.p["colour_tolerance"]:
            return "Empty"
        return "Unknown"

    def update(self, row):
        dt = ((row["tick"] - self.previous["tick"]) & 0xFFFFFFFF) / 1000
        if not 0 < dt <= 0.24:
            raise ValueError("Telemetry timing changed or the board restarted.")
        if row["gyro_ok"] != 1:
            raise ValueError("Gyro signal missing during delivery.")
        self.time += dt
        rot = [-(row[k] - self.zero[k]) * scale for k,scale in zip(("left", "right"),self.scales)]
        delta = [-(row[k] - self.previous[k]) * scale for k,scale in zip(("left", "right"),self.scales)]
        self.previous = row
        rack = (row["rack"] - self.zero["rack"]) / self.p["rack_ticks_out"]
        if not -0.035 <= rack <= 1.035 or row["jaw_state"] == 0:
            raise ValueError("Rack outside usable travel or unknown jaw reference.")
        sample = dict(
            time_s=self.time,
            wheel_rad=rot,
            gyro_rad_s=[
                0,
                0,
                math.radians((row["gz"] - self.gyro_bias) / 65.5) * self.p["gyro_z_sign"],
            ],
            odometry_source="Surveyed start, wheel encoders and measured gyro",
            sonar_m=row["sonar"] / 1000,
            rack_m=rack * self.stroke,
            rack_stowed=abs(row["rack"] - self.zero["rack"]) <= 8,
            jaw_state=row["jaw_state"],
            colour_id=row["colour_seq"],
            cube_colour=self.colour(row),
        )
        action = self.mission.step(sample)
        if action["phase"] in ("hold", "fault"):
            return action, [0] * 4
        # Feed-forward from the bench rates, with proportional wheel-speed correction.
        wheel_pwm = []
        for want, moved, rate, scale in zip(action["wheel_rad_s"], delta, self.gains,self.scales):
            demand = (want + 0.25 * (want - moved / dt)) / (rate * scale) * 140
            dead=self.p.get("wheel_dead_pwm",0)
            if demand: demand=math.copysign(dead+abs(demand)*(140-dead)/140,demand)
            wheel_pwm.append(-round(max(-180, min(180, demand))) if abs(want) > 0.005 else 0)
        error = action["rack_m"] / self.stroke - rack
        cap = self.p["rack_pwm_cap"]
        rack_pwm = 0 if abs(error) <= 0.010 or any(wheel_pwm) else round(
            math.copysign(min(cap, cap * (0.50 + 2 * abs(error))), error))
        phase = action["phase"]
        # The board alone times the output. Repeated commands retain their state.
        jaw_request = 1 if phase == "grasp" else -1 if phase == "release" else 0
        if jaw_request:
            rack_pwm = 0
        wheel_pwm.extend((rack_pwm, jaw_request))
        return action, wheel_pwm


def write(link, message):
    link.write((message + "\n").encode("ascii"))


def read(link, predicate, timeout=0.6):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        line = link.readline().decode("ascii", "replace").strip()
        if line in ("WATCHDOG_STOP", "SENSOR_STOP", "INTERLOCK_STOP", "JAW_INTERRUPTED", "RACK_LIMIT_STOP", "RACK_PROGRESS_STOP"):
            raise ValueError(line)
        if predicate(line):
            return line
    raise ValueError("Mission board response timed out.")


def run(bench, drive_profile, *, empty_test=False):
    p = validated(json.loads(PROFILE.read_text()))
    if p.get("simulation_only") or p.get("route_and_retention_verified") is not True:
        raise ValueError("Confirm the new route clearance and mounted retention readings before physical delivery.")
    port = megapi.choose_port()
    logs = bench / "logs" / "delivery"
    logs.mkdir(parents=True, exist_ok=True)
    file = logs / (datetime.now().astimezone().strftime("%Y%m%d-%H%M%S-%f") + ".jsonl")
    with (
        serial.Serial(port, 115200, timeout=0.035, write_timeout=0.1, exclusive=True) as link,
        file.open("x") as log,
    ):
        print("Mission record:", file)
        log.write(json.dumps(dict(profile=p, drive_profile=drive_profile, port=port, empty_test=empty_test)) + "\n")
        time.sleep(2)
        write(link, "?")
        read(link, lambda s: s == IDENTITY)
        active_error = None
        try:
            write(link, "INIT " + str(p["sonar_port"]))
            if read(link, lambda s: s in ("READY", "SENSORS_ONLY")) != "READY":
                raise ValueError(
                    "Check the gyro, colour sensor and configured sonar port. Use option I for disarmed readings."
                )
            print(
                "The 0.7 s A4 tests are separate. Delivery uses the full arena and a clear USB tether."
            )
            print(
                "Set the north-colony axle mark (143, 440 mm) facing south. Rack at its marked safe stow position, jaws physically open and empty. " + ("Leave D2 empty." if empty_test else "Put Water at D2.")
            )
            if input("Type RUN to start delivery > ").strip() != "RUN":
                log.write(json.dumps(dict(event="cancelled")) + "\n")
                return
            link.reset_input_buffer()
            print("Measuring gyro bias. Keep the chassis still.")
            stationary = [telemetry(read(link, lambda s: s.startswith("S2,"))) for _ in range(50)]
            rates = [r["gz"] for r in stationary]
            if (
                not all(r["gyro_ok"] for r in stationary)
                or statistics.pstdev(rates) > 65.5
                or any(
                    abs(r[k] - stationary[0][k]) > 2
                    for r in stationary
                    for k in ("left", "right", "rack")
                )
            ):
                raise ValueError(
                    "Check the MPU-6050 connection and keep all axes stationary for gyro calibration."
                )
            first = stationary[-1]
            if first["armed"]:
                raise ValueError("Expected idle firmware before start.")
            drive = MissionDrive(
                p,
                first,
                [drive_profile[k] for k in ("left_ticks_per_second", "right_ticks_per_second")],
                statistics.mean(rates),
            )
            if drive.colour(first) != "Empty":
                raise ValueError("Empty gripper reference did not match at the start.")
            write(link, "REF {rack_ticks_out} {jaw_close_ms} {jaw_open_ms} {jaw_pwm_cap}".format(**p))
            read(link, lambda s: s == "REFERENCED")
            log.write(json.dumps(dict(event="reference", firmware=IDENTITY, rack=first["rack"])) + "\n")
            write(link, "ARM")
            read(link, lambda s: s == "ARMED")
            last_phase = None
            while True:
                row = telemetry(read(link, lambda s: s.startswith("S2,"), 0.2))
                if row["armed"] != 1:
                    raise ValueError("Board stopped the mission.")
                action, pwm = drive.update(row)
                phase = action["phase"]
                if empty_test and phase in ("align","extend","line_up_jaws","grasp"):
                    write(link,"!")
                    raise ValueError("Unexpected candidate during empty test. Stopped before pickup.")
                write(link, "!" if phase in ("fault", "hold") else "D " + " ".join(map(str, pwm)))
                log.write(
                    json.dumps(
                        dict(
                            sensor=row,
                            phase=phase,
                            pwm=pwm,
                            estimate_m=action["estimate_m"],
                            heading_deg=action["heading_deg"],
                            reason=action["fault_reason"],
                        )
                    )
                    + "\n"
                )
                if phase != last_phase:
                    print(f"{drive.time:.1f} s   {phase}", flush=True)
                    log.flush()
                    last_phase = phase
                if phase == "fault":
                    raise ValueError(action["fault_reason"])
                if phase == "hold":
                    print(
                        "The gripper reads empty after release. Check where the cube finished in Habitat."
                    )
                    break
        except BaseException as exc:
            active_error = exc
            with suppress(OSError):
                log.write(
                    json.dumps(dict(event="interrupted", reason=str(exc) or type(exc).__name__))
                    + "\n"
                )
            raise
        finally:
            try:
                write(link, "!")
                read(link, lambda s: s == "STOPPED")
            except (OSError, ValueError) as stop_error:
                print(f"Stop acknowledgement missing: {stop_error}. Board timeout applies; switch off motor power.")
                if active_error is None:
                    raise
        try:
            observed = input(
                "Where did the cube finish? Enter the measured centre or an observation, or Return to skip > "
            ).strip()
        except (EOFError, KeyboardInterrupt):
            observed = ""
        log.write(
            json.dumps(
                dict(event="empty gripper observed", reason=observed or "Physical placement unmeasured")
            )
            + "\n"
        )


def inspect(jog=False):
    """Inspect signals, or explicitly request a bounded jaw pulse."""
    profile = json.loads(PROFILE.read_text())
    port_id = profile.get("sonar_port")
    if port_id is None:
        port_id = 0  # Read encoders and I2C without pinging a socket.
    if port_id not in (0, 6):
        raise ValueError("Unsupported sonar port.")
    with serial.Serial(
        megapi.choose_port(), 115200, timeout=0.035, write_timeout=0.1, exclusive=True
    ) as link:
        time.sleep(2)
        write(link, "?")
        read(link, lambda s: s == IDENTITY)
        write(link, "!")
        read(link, lambda s: s == "STOPPED")
        write(link, "INIT " + str(port_id))
        read(link, lambda s: s in ("READY", "SENSORS_ONLY"))
        if jog:
            slot = "4"
            pwm = int(
                input(
                    "Signed raw PWM (-90 to 90). Start low with the mechanism clear of its stops > "
                )
            )
            if not 0 < abs(pwm) <= 90:
                raise ValueError("Choose a nonzero PWM within the limit.")
            if input("Type JOG for one 100 ms pulse > ").strip() != "JOG":
                return
            try:
                write(link, f"JOG {slot} {pwm}")
                read(link, lambda s: s == "JOGGING")
                read(link, lambda s: s == "JOG_END")
            finally:
                write(link, "!")
                read(link, lambda s: s == "STOPPED")
            print("Jaw pulse ended. Check movement visually.")
            return
        print(
            "Disarmed. Show the gripper's optical sensor Water, then an empty view."
        )
        print(
            "Each Return captures wheel and rack ticks, echo in mm and LED differential RGB/clear. Q returns to menu."
        )
        while input("Capture > ").strip().lower() != "q":
            link.reset_input_buffer()
            row = telemetry(read(link, lambda s: s.startswith("S2,")), strict=False)
            if row["armed"]:
                write(link, "!")
                raise ValueError("Unexpected armed response.")
            print(
                "L / R / rack:",
                *(row[k] for k in ("left", "right", "rack")),
                "  Gyro Z counts:",
                row["gz"] if row["gyro_ok"] else "missing",
                "  Echo mm:",
                row["sonar"],
                "  Colour status / LED RGB/clear:",
                row["colour_status"],
                [round(x, 3) for x in row["ratios"]],
            )


def firmware_command(bench, name, device):
    candidates = sorted(
        (Path.home() / "Library/Arduino15/packages/arduino/tools/avrdude").glob("*/bin/avrdude")
    )
    if not candidates:
        raise ValueError("Install the Arduino AVR board tools before uploading.")
    tool = candidates[-1]
    image = bench / "firmware" / (name + ".hex")
    if not image.is_file():
        raise ValueError(f"Firmware image is missing: {image}")
    return [
        str(tool),
        "-C",
        str(tool.parents[1] / "etc/avrdude.conf"),
        "-p",
        "atmega2560",
        "-c",
        "wiring",
        "-P",
        device,
        "-b",
        "115200",
        "-D",
        "-U",
        f"flash:w:{image}:i",
    ]


def install_firmware(bench):
    import subprocess

    choices = {"1": "hw_robot", "2": "usb_delivery", "3": "hw_team"}
    name = choices.get(
        input("1 = drive/line bench firmware, 2 = delivery firmware, 3 = team commissioning, Return = cancel > ").strip()
    )
    if not name:
        return
    device = megapi.choose_port()
    command = firmware_command(bench, name, device)
    if input(f"Replace the sketch on {device} with {name}? Type UPLOAD > ").strip() == "UPLOAD":
        subprocess.run(command, check=True)
        print("Flash write and read-back verification completed.")
