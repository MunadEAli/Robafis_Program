"""Drive the December chassis in a local rehearsal or through the Governor."""
import math
import os
import socket
import sys
import time
from pathlib import Path

from controller import Keyboard, Supervisor

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "controllers" / "robot_link"))
from robot_link import Devices
from colony.december import CLOSED, MAX_STROKE, OPEN, Delivery
from colony.protocol import PacketStream
from colony.supervision import Endpoint


class DecemberEndpoint(Endpoint):
    def start_mission(self, now, *, recovery=False):
        self.mission = Delivery(stroke_limit=min(.095,MAX_STROKE))
        self.mission_epoch = now

    def resume_blocker(self, sample):
        if self.state == "stopped":
            return "Reload the December rehearsal to restore its surveyed start."
        return None


def run():
    robot = Supervisor()
    period = int(robot.getBasicTimeStep()) * 2
    mode = os.environ.get("COLONY_DECEMBER_MODE", "demo")
    devices = Devices(robot, december=True)
    keyboard = robot.getKeyboard()
    keyboard.enable(period)
    endpoint = DecemberEndpoint(devices, "y-first")
    endpoint.can_locate = False
    endpoint.locate_mode = None
    target, jaw = 0., OPEN
    devices.drive(dict(wheel_rad_s=[0, 0], jaw_rad=OPEN, rack_m=0.))
    connection, retry_at, seq = None, 0., 0
    last_phase = None
    upper_gear = robot.getFromDef("UPPER_GEAR").getField("rotation")
    robot.setLabel(0, "12 DEC | ALIGNED OPTICS  |  " + mode.upper(), .025, .82, .04, 0xFFFFFF, 0, "Arial")
    try:
        while robot.step(period) != -1:
            sample = devices.sample(robot.getTime())
            # Render the visible spur gear counter-rotating with the wheel.
            upper_gear.setSFRotation([0, 1, 0, -sample["wheel_rad"][1] % math.tau])
            keys = set()
            key = keyboard.getKey()
            while key >= 0:
                keys.add(key)
                key = keyboard.getKey()
            if mode != "governor" and ord("N") in keys and (endpoint.completed or endpoint.state == "stopped"):
                robot.worldReload()
                robot.step(period)
                return
            if ord(" ") in keys:
                endpoint.stop("Operator stop")
            if mode == "manual" and endpoint.state != "stopped":
                forward = 2 * (bool(keys & {Keyboard.UP, ord("W")}) - bool(keys & {Keyboard.DOWN, ord("S")}))
                turn = bool(keys & {Keyboard.LEFT, ord("A")}) - bool(keys & {Keyboard.RIGHT, ord("D")})
                if ord("E") in keys:
                    target = MAX_STROKE
                if ord("R") in keys:
                    target = 0
                if ord("C") in keys:
                    jaw = CLOSED
                if ord("O") in keys:
                    jaw = OPEN
                devices.drive(dict(wheel_rad_s=[forward-turn, forward+turn], jaw_rad=jaw, rack_m=target))
            elif mode == "governor":
                if connection is None and time.monotonic() >= retry_at:
                    try:
                        connection = socket.create_connection(("127.0.0.1", int(os.environ["COLONY_DECEMBER_PORT"])), timeout=.1)
                        stream = PacketStream(connection)
                    except OSError:
                        retry_at = time.monotonic() + .2
                if connection is not None:
                    try:
                        seq += 1
                        endpoint.exchange(stream, seq, sample)
                    except (ValueError, OSError, EOFError) as error:
                        print("Governor link:", error, flush=True)
                        connection.close()
                        connection = None
                        retry_at = time.monotonic() + .2
            elif mode == "demo":
                if endpoint.state == "idle" and sample["rack_stowed"] and sample["time_s"] > .35:
                    endpoint.supervise(dict(v=1, kind="command", seq=0, boot=endpoint.boot, action="start"), 0, sample)
                endpoint.step(sample)
            phase = endpoint.stop_reason or endpoint.report.get("phase", endpoint.state)
            if phase != last_phase:
                if endpoint.stop_reason and endpoint.report.get("phase") == "fault":
                    print(f"Rack {sample['rack_m'] * 1000:.1f} mm, jaws {sample['jaw_measured_rad']}", flush=True)
                print(f"December {sample['time_s']:.2f} s   {phase}", flush=True)
                last_phase = phase
            tip = ("WASD/arrows drive   E/R rack   C/O jaws" if mode == "manual" else
                   "Click Start in Governor" if mode == "governor" and phase == "idle" else "D2 Water to Habitat  |  Provisional gripper and sonar")
            hint = "N starts a fresh run" if mode != "governor" and (endpoint.completed or endpoint.state == "stopped") else "Space stops"
            status = "REHEARSAL COMPLETE" if phase == "hold" else phase.replace("_", " ")
            robot.setLabel(1, f"{tip}   |   {status}   |   {hint}", .025, .88, .032, 0xFFFFFF, 0, "Arial")
    finally:
        if connection is not None:
            connection.close()


if __name__ == "__main__":
    run()
