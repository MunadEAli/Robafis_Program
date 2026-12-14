"""Webots robot-side stand-in for the physical firmware."""
import math
import json
import socket
import sys
import time
from pathlib import Path

from controller import Camera, Supervisor

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from colony.navigation import observation_band
from colony.protocol import COMMAND_TIMEOUT, PORT, PacketStream, validate_command
from colony.supervision import Endpoint

SIGNS = (-1, 1)


def read_line(camera):
    """Estimate the stripe centre across a downward-facing reflectance array."""
    image = camera.getImage()
    width = camera.getWidth()
    middle_row = camera.getHeight() // 2
    dark_pixels = []
    for column in range(width):
        rgb = [
            Camera.imageGetRed(image, width, column, middle_row),
            Camera.imageGetGreen(image, width, column, middle_row),
            Camera.imageGetBlue(image, width, column, middle_row),
        ]
        if max(rgb) < 95:
            dark_pixels.append(column)
    dark_fraction = len(dark_pixels) / width
    if not dark_pixels or dark_fraction > .5:
        return None, dark_fraction
    centre = sum(dark_pixels) / len(dark_pixels)
    footprint_m = 2 * 0.036 * math.tan(camera.getFov() / 2)
    return ((width - 1) / 2 - centre) * footprint_m / width, dark_fraction


class Devices:
    def __init__(self, robot, actuator_scale=1.0, interrupted=False, *, december=False):
        self.december=december
        if december:
            from colony.prototype import Beam, A, RACK_SPEED, TPR
            from colony.optics import Optical
            self.optical=Optical()
            self.path_length=robot.getDevice("light path")
            self.path_length.enable(int(robot.getBasicTimeStep()))
            self.beam=Beam()
            self.jaw_state=1
            self.jaw_start=self.tick=0
            self.axis=A
            self.scales=TPR
            self.rack_speed=RACK_SPEED
        self.actuator_scale = actuator_scale
        drive_name = "drive" if december else "motor"
        self.wheels = [robot.getDevice(f"{side} {drive_name}") for side in ("left", "right")]
        self.encoders = [robot.getDevice(f"{side} encoder") for side in ("left", "right")]
        self.jaws = [robot.getDevice(f"jaw {sign}") for sign in SIGNS]
        self.jaw_angles = [robot.getDevice(f"jaw angle {sign}") for sign in SIGNS]
        (self.rack, self.extension, self.sonar, self.colour, self.line, self.gyro, self.accel) = [
            robot.getDevice(name) for name in (
                "rack", "extension", "left ultrasonic" if december else "right sonar", "gripper colour",
                "line reflectance", "chassis gyro", "chassis accelerometer",
            )
        ]
        self.pinion = None if december else robot.getDevice("pinion")
        self.rear_border = None if december else robot.getDevice("rear border reflectance")
        interval = int(robot.getBasicTimeStep())
        if self.rear_border is not None:
            self.rear_border.enable(interval)
        for device in (*self.encoders, *self.jaw_angles, self.extension, self.sonar,
                       self.colour, self.line, self.gyro, self.accel):
            device.enable(interval)
        for wheel in self.wheels:
            wheel.setPosition(float("inf"))
            wheel.setVelocity(0)
        self.drag = [robot.getDevice(f"{side} coast damping") for side in ("left", "right")] if interrupted else []
        self.powered = not interrupted
        if interrupted:
            self.set_power(False)
        else:
            self.rack.setPosition(0)
            self.rack.setVelocity(self.rack_speed if december else .045)

    def set_power(self, enabled):
        self.powered = enabled
        for motor in (*self.wheels, *self.jaws):
            motor.setAvailableTorque(motor.getMaxTorque() if enabled else 0)
        if self.pinion is not None:
            self.pinion.setAvailableTorque(self.pinion.getMaxTorque() if enabled else 0)
        self.rack.setAvailableForce(self.rack.getMaxForce() if enabled else 0)
        for brake in self.drag:
            if brake is not None:
                brake.setDampingConstant(0 if enabled else .04)

    def sample(self, now):
        image, width = self.colour.getImage(), self.colour.getWidth()
        def pixel(x, y):
            return [reader(image, width, x, y)
                    for reader in (Camera.imageGetRed, Camera.imageGetGreen, Camera.imageGetBlue)]

        rgb = pixel(4, 4)
        if self.december:
            rgb=[round(sum(pixel(x,y)[i] for x in (1,4,6) for y in (1,4,6))/9) for i in range(3)]
            self.tick=round(now*1000)
            gap=1000*self.path_length.getRangeImage()[36]
            self.optical.sample(self.tick,rgb,math.isfinite(gap),gap)
            if self.jaw_state in (2,4) and self.tick-self.jaw_start>=self.axis["jaw_ms"]:
                self.jaw_state+=1
        colour = observation_band(rgb)
        # A vertical card viewed mostly from above can produce an isolated
        # coloured pixel. Require the centre band across the camera footprint.
        coverage = (sum(observation_band(pixel(x, y)) == colour for x in (1, 4, 6) for y in (1, 4, 6)) / 9
                    if colour is not None else 0)
        offset, dark_fraction = read_line(self.line)
        result={
            "time_s": now,
            "wheel_rad": [encoder.getValue() for encoder in self.encoders],
            "rack_m": self.extension.getValue(),
            "rack_stowed": abs(self.extension.getValue()) < .002,
            "sonar_m": self.sonar.getValue(),
            "rgb": rgb,
            "card_colour_coverage": coverage,
            "line_offset_m": offset,
            "line_dark_fraction": dark_fraction,
            "rear_border_dark": (read_line(self.rear_border)[1] >= .75 if self.rear_border is not None else None),
            "jaw_measured_rad": [sensor.getValue() for sensor in self.jaw_angles],
            "gyro_rad_s": self.gyro.getValues(),
            "accel_m_s2": self.accel.getValues(),
        }

        if self.december:
            result.update(jaw_state=self.jaw_state,cube_colour=self.optical.label(),colour_id=self.optical.seq,
                          sonar_m=.001*self.beam.read(self.tick,1000*result["sonar_m"]),
                          wheel_rad=[round(a*k)/k for a,k in zip(result["wheel_rad"],self.scales)])
        return result

    def drive(self, command):
        if self.december:
            closing=command["jaw_rad"]<0
            if (closing and self.jaw_state in (1,4,5)) or (not closing and self.jaw_state in (2,3)):
                self.jaw_state=2 if closing else 4
                self.jaw_start=self.tick
            command=dict(command,rack_speed_m_s=self.rack_speed,jaw_speed_rad_s=.39*1000/self.axis["jaw_ms"])
        if not self.powered:
            self.set_power(True)
        for motor, velocity in zip(self.wheels, command["wheel_rad_s"]):
            motor.setVelocity(velocity)
        for sign, jaw in zip(SIGNS, self.jaws):
            jaw.setVelocity(command.get("jaw_speed_rad_s", 2.0) * self.actuator_scale)
            jaw.setPosition(sign * command["jaw_rad"])
        self.rack.setVelocity(command.get("rack_speed_m_s", 0.045) * self.actuator_scale)
        self.rack.setPosition(command["rack_m"])
        if self.pinion is not None:
            self.pinion.setPosition(self.extension.getValue() / 0.010)

    def hold(self):
        for wheel in self.wheels:
            wheel.setVelocity(0)
        self.rack.setPosition(max(0, min(self.axis["stroke_mm"]*.001 if self.december else .095, self.extension.getValue())))
        for jaw, sensor in zip(self.jaws, self.jaw_angles):
            jaw.setPosition(sensor.getValue())
        if self.pinion is not None:
            self.pinion.setPosition(self.extension.getValue() / 0.010)


def run():
    robot = Supervisor()
    start_profile = sys.argv[2] if len(sys.argv) > 2 else None
    actuator_scale = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    interval = int(robot.getBasicTimeStep())
    period = 2 * interval
    port = int(sys.argv[1]) if len(sys.argv) > 1 else PORT
    profile = sys.argv[4] if len(sys.argv) > 4 else None
    duration = int(sys.argv[6]) if len(sys.argv) > 6 else None
    hints = json.loads(sys.argv[7]) if len(sys.argv) > 7 else {}
    trial_root = Path(__file__).resolve().parents[2]
    match_start = trial_root / "match-start"
    checkpoint = trial_root / "onboard-match.json" if duration and profile != "opponent" else None
    interrupted = checkpoint is not None and match_start.exists()
    devices = Devices(robot, actuator_scale, interrupted)
    endpoint = (Endpoint(devices, start_profile, sys.argv[5], duration, checkpoint=checkpoint,
                         interrupted=interrupted, fixed_border_search=devices.rear_border is not None, **hints) if profile else None)
    offline_until = robot.getTime() + 4 if interrupted and (trial_root / "power-cut").exists() else 0
    referee_stop = trial_root / ("referee-stop-opponent" if profile == "opponent" else "referee-stop")
    connection = None
    state, seq, retry_at = "idle", 0, 0
    last_match_state = None

    def audit_match():
        nonlocal last_match_state
        if duration:
            report = endpoint.report
            state = (endpoint.state, report.get("phase"), endpoint.stop_reason, report.get("deliveries_inferred"))
            if state != last_match_state:
                last_match_state = state
                name = "opponent-audit.jsonl" if profile == "opponent" else "robot-audit.jsonl"
                with (trial_root / name).open("a") as audit:
                    audit.write(json.dumps(dict(time_s=robot.getTime(), state=state[0], phase=state[1], boot=endpoint.boot,
                                               reason=state[2], target=report.get("target_station"),
                                               observation=report.get("territory_known"),
                                               deliveries=state[3], estimate_m=report.get("estimate_m"),
                                               x_allowance_m=report.get("x_allowance_m"))) + "\n")
    try:
        while robot.step(period) != -1:
            if duration and referee_stop.exists():
                reason = referee_stop.read_text().strip()
                if reason in ("Match time elapsed", "Territory collapsed"):
                    endpoint.completed = True
                endpoint.stop(reason)
            if profile == "opponent":
                sample = devices.sample(robot.getTime())
                endpoint.packet(seq, sample)
                if endpoint.state == "idle" and match_start.exists() and sample["rack_stowed"]:
                    endpoint.supervise(dict(v=1, kind="command", seq=seq,
                                            boot=endpoint.boot, action="start"), seq, sample)
                endpoint.step(sample)
                audit_match()
                continue
            if robot.getTime() < offline_until:
                continue
            if connection is None:
                if time.monotonic() < retry_at:
                    continue
                try:
                    connection = socket.create_connection(("127.0.0.1", port), timeout=0.1)
                    stream = PacketStream(connection)
                except OSError:
                    retry_at = time.monotonic() + 0.2
                    continue
            seq += 1
            try:
                sample = devices.sample(robot.getTime())
                if endpoint:
                    endpoint.exchange(stream, seq, sample)
                    audit_match()
                    if duration and endpoint.epoch is not None and not match_start.exists():
                        match_start.write_text(str(endpoint.epoch))
                    continue
                stream.send(dict(v=1, kind="telemetry", seq=seq, state=state,
                                 start_profile=start_profile, sample=sample))
                command = stream.receive(COMMAND_TIMEOUT)
                validate_command(command, seq, allow_reset=True)
            except (OSError, ValueError, EOFError) as error:
                if endpoint:
                    audit_match()
                if state == "running":
                    devices.hold()
                    state = "stopped"
                print(f"Governor link interrupted: {error}", flush=True)
                connection.close()
                connection = None
                retry_at = time.monotonic() + 0.2
                continue
            if command["action"] == "reset":
                devices.hold()
                robot.worldReload()
                robot.step(interval)
                return
            if command["action"] == "stop" and state != "stopped":
                devices.hold()
                state = "stopped"
            elif command["action"] == "drive" and state in ("idle", "running"):
                if state == "idle" and abs(devices.extension.getValue()) >= .002:
                    devices.hold()
                    state = "fault"
                else:
                    devices.drive(command)
                    state = "running"
            elif command["action"] == "idle" and state == "running":
                devices.hold()
                state = "stopped"
    finally:
        if connection is not None:
            connection.close()


if __name__ == "__main__":
    run()
