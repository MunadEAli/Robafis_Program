"""Independent Webots observer for the automated trial runner."""
import json
from pathlib import Path
import sys

from controller import Supervisor

robot = Supervisor()
root = Path(__file__).resolve().parents[2]
chassis = robot.getFromDef("CHASSIS")
cube = robot.getFromDef("TARGET")
rig = [robot.getFromDef(name) for name in ("CARRIAGE", "LEFT_PAD", "RIGHT_PAD")]
truth = root / "truth.json"
dropped = False
indicator = robot.getFromDef("STATUS_COLOR")
changed = False
returned = False
pose_before_return = None
restarted = False
start_position = chassis.getField("translation").getSFVec3f()
start_rotation = chassis.getField("rotation").getSFRotation()


def planar_pose(node):
    position = node.getPosition()
    orientation = node.getOrientation()
    return [*position[:2], orientation[0], orientation[3]]

settings = root / "match-settings.json"
referee = None
loads = [robot.getFromDef(f"INDUSTRY_LOAD_{i}") for i in range(2)]
if settings.exists():
    sys.path.insert(0, str(root))
    from match_referee import MatchReferee

    match_settings = json.loads(settings.read_text())
    referee = MatchReferee(robot, root, match_settings, planar_pose)

with (root / "motion.jsonl").open("w", buffering=1) as motion:
    while robot.step(32) != -1:
        if pose_before_return is not None:
            (root / "test-relocation.json").write_text(json.dumps(dict(before=pose_before_return, after=planar_pose(chassis))))
            pose_before_return = None
        if not restarted and (root / "power-cut").exists():
            restarted = True
            chassis.restartController()
            if referee is not None:
                referee.event("test_power_interruption", player=0)
        if not returned and (root / "return-to-start").exists():
            position, rotation = start_position, start_rotation
            test_return = root / "test-return.json"
            if test_return.exists():
                pose_before_return = planar_pose(chassis)
                x, y, yaw = json.loads(test_return.read_text())
                position, rotation = [x, y, start_position[2]], [0, 0, 1, yaw]
            chassis.getField("translation").setSFVec3f(position)
            chassis.getField("rotation").setSFRotation(rotation)
            chassis.resetPhysics()
            if referee is not None and (d2_setup := match_settings.get("border_d2")):
                on_deposit = [(name, node) for name, (index, node) in referee.cubes.items()
                              if index == 1 and abs(node.getPosition()[0]) < .1 and abs(node.getPosition()[1]) < .1]
                for _, node in on_deposit:
                    # An empty deposit is modelled by parking its cube on the
                    # flat field outside all marked boxes.
                    destination = [.57, -.48, .015] if d2_setup == "empty" else [.065, .035, .015]
                    node.getField("translation").setSFVec3f(destination)
                    node.resetPhysics()
                if d2_setup == "shifted" and not on_deposit:
                    raise RuntimeError("The D2 shift trial needs a cube in the deposit at relocation")
                referee.respawn.pop(1, None)
                (root / "test-d2.json").write_text(json.dumps(d2_setup))
            returned = True
            (root / "return-complete").touch()
        if referee is not None:
            if returned and all(loads):
                motion.write(json.dumps(dict(time_s=robot.getTime(), robot=planar_pose(chassis),
                                             loads=[node.getPosition() for node in loads])) + "\n")
            if referee.tick(robot.getTime()) or (root / "finished").exists():
                if match_settings["visual"]:
                    robot.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
                else:
                    robot.simulationQuit(0)
                break
            continue
        if not dropped and (root / "drop").exists():
            cube.getField("translation").setSFVec3f([-.60, 0, .03])
            cube.resetPhysics()
            dropped = True
        if indicator and not changed and (root / "indicator-change").exists():
            indicator.getField("baseColor").setSFColor([.95, .85, .025])
            changed = True
        sample = {"time_s": robot.getTime(), "robot": planar_pose(chassis), "cube": cube.getPosition(),
                  "mechanism": [planar_pose(part) for part in rig]}
        motion.write(json.dumps(sample, separators=(",", ":")) + "\n")
        temp = truth.with_suffix(".tmp")
        temp.write_text(json.dumps(sample))
        temp.replace(truth)
        if (root / "finished").exists() or robot.getTime() > 125:
            robot.simulationQuit(0)
            break
