"""Run independent physical-cube and stop checks on the December rehearsal."""
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time

ROOT = Path(__file__).resolve().parents[2 if Path(__file__).stem == "december_observer" else 1]
sys.path.insert(0, str(ROOT))
from colony.host import Governor, run_transport

CASES = ("nominal", "shifted", "empty", "wrong-colour", "governor", "stop")
WEBOTS = "/Applications/Webots R2025b.app/Contents/MacOS/webots"


def observe():
    from controller import Supervisor
    referee = Supervisor()
    cube = referee.getFromDef("SONAR_TARGET")
    body = referee.getFromDef("CHASSIS")
    carriage=referee.getFromDef("CARRIAGE")
    samples = []
    while referee.step(64) != -1:
        p,q=body.getPosition(),carriage.getPosition()
        rot=body.getOrientation()
        from colony.prototype import G
        ext=sum((q[i]-p[i])*rot[i*3+1] for i in range(3))*1000-G["jaw_home_mm"]+94
        samples.append([referee.getTime(),p,cube.getPosition(),rot[0],rot[3],ext])
        if referee.getTime() >= 58:
            Path(os.environ["COLONY_CHECK_TRACE"]).write_text(json.dumps(samples))
            referee.simulationQuit(0)
            return


def setup(folder):
    for directory in ("colony", "controllers/as_built_drive", "controllers/robot_link", "worlds/textures"):
        shutil.copytree(ROOT / directory, folder / directory)
    shutil.copytree(ROOT/"bench_compare",folder/"bench_compare")
    shutil.copytree(ROOT.parents[1]/"Codes/Test/src/core",folder/"core")
    observer = folder / "controllers" / "december_observer"
    observer.mkdir()
    shutil.copyfile(__file__, observer / "december_observer.py")
    for controller in (folder / "controllers").iterdir():
        (controller / "runtime.ini").write_text(f"[python]\nCOMMAND = {sys.executable}\n")
    return (ROOT / "worlds/current_robot.wbt").read_text()


def run_case(case, folder, world, executable, *, realtime=False):
    if case=="robot":
        world=world.replace('translation 0 0 .015','translation -.35 -.3 .015',1)
        world+='\nSolid { translation 0 0 .055 boundingObject Box { size .19 .12 .11 } }\n'
    if case=="stationary":
        from colony.prototype import G,R
        world=world.replace('translation 0.143 0.44 .0008',f'translation {G["jaw_x_mm"]/1000} {R["scan_y"]/1000} .0008').replace('rotation 0 0 1 -1.570796327','rotation 0 0 1 3.141592654')
    if case in ("near","far","rotated","box","slip","photo","short-close"):
        if case in ("near","far"):
            y=.025 if case=="near" else -.085
            world=world.replace("translation 0 0 .015",f"translation 0 {y} .015")
        elif case=="rotated":
            world=world.replace("translation 0 0 .015","translation 0 0 .015 rotation 0 0 1 .785398")
        elif case=="box":world=world.replace("size .03 .03 .03","size .16 .03 .03")
        elif case=="slip":world=world.replace("coulombFriction [1.8]","coulombFriction [.02]")
        elif case=="photo":
            from verification.generate import generate
            from colony.prototype import G
            world=generate(G["photo_optical_mm"])
    if case == "empty":
        world = world.replace("translation 0 0 .015", "translation -.35 0 .015")
    elif case == "shifted":
        world = world.replace("translation 0 0 .015", "translation -.012 .002 .015")
    elif case == "wrong-colour":
        world = world.replace("baseColor .08 .36 .78", "baseColor .85 .03 .02")
    path = folder / "worlds" / (case + ".wbt")
    path.write_text(world + '\nRobot { name "Referee" supervisor TRUE controller "december_observer" }\n')
    trace = folder / (case + ".json")
    env = dict(os.environ, COLONY_CASE=case,COLONY_CHECK_TRACE=str(trace), COLONY_DECEMBER_MODE="demo")
    closing = threading.Event()
    governor = None
    if case in ("governor", "stop"):
        governor = Governor(mission="y-first", supervised=True)
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        transport = threading.Thread(target=run_transport,
            args=(governor, ("127.0.0.1", port), None, None, closing, None), daemon=True)
        transport.start()
        env.update(COLONY_DECEMBER_MODE="governor", COLONY_DECEMBER_PORT=str(port))
    log = folder / (case + ".log")
    started = stopped = False
    try:
        with log.open("w") as console:
            proc = subprocess.Popen([executable, "--batch", "--mode=realtime" if realtime else "--mode=fast", "--stdout", "--stderr", str(path)],
                                    env=env, stdout=console, stderr=subprocess.STDOUT)
            deadline = time.monotonic() + 90
            try:
                while proc.poll() is None:
                    if time.monotonic() > deadline:
                        raise TimeoutError(case)
                    if governor:
                        status, _ = governor.current()
                        if not started and status.sample and status.sample["time_s"] > 1:
                            started = governor.start()
                        if case == "stop" and not stopped and status.phase == "approach" and status.sample["time_s"] > 3:
                            governor.stop()
                            stopped = True
                    time.sleep(.015)
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=10)
        output = log.read_text()
        if os.getenv("COLONY_REPORT"):
            out=Path(os.environ["COLONY_REPORT"])
            out.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(log,out/log.name)
            if trace.exists():shutil.copyfile(trace,out/trace.name)
        if proc.returncode or not trace.exists() or "ERROR:" in output:
            raise RuntimeError(output)
        samples = json.loads(trace.read_text())
        from verification.sweep import assess
        from colony.prototype import G
        sweep=assess(samples,G["photo_optical_mm" if case=="photo" else "rehearsal_optical_mm"])
        print(case,sweep,flush=True)
        _, robot, cube = samples[-1][:3]
        if case in ("empty", "wrong-colour"):
            reason = "No cube detected" if case == "empty" else "Water colour not confirmed"
            passed = reason in output and " s   release" not in output and math.dist(cube, samples[0][2]) < .003
        elif case == "stop":
            passed = (started and stopped and "Governor emergency stop" in output and .27 < robot[1] < .47
                      and math.dist(robot, samples[-50][1]) < .001)
        else:
            passed = ((not governor or started) and " s   hold" in output
                      and abs(cube[0] - .225) < .053 and abs(cube[1] - .375) < .053
                      and abs(cube[2] - .015) < .002 and math.dist(cube, samples[-50][2]) < .001)
        if case in ("nominal","shifted","governor"):
            passed=passed and sweep["dual_samples"]==0 and sweep["boundary_mm"]>0 and sweep["longest_s"]<=20
        if case=="stationary":
            ok=(" s   hold" in output and " s   release" in output
                and max(math.dist(p[:2],samples[0][1][:2]) for _,p,*_ in samples)<.005
                and max(q[2][1] for q in samples)>.075 and math.hypot(*cube[:2])<.015)
            if not ok:raise RuntimeError("Stationary pickup or release failed, see trace")
            return dict(case=case,outcome="stationary pickup and return",final_mm=[round(v*1000,1) for v in cube])
        if case not in CASES:
            if "Traceback" in output: raise RuntimeError(output)
            return dict(case=case,placed=passed,sweep=sweep,final_mm=[round(v*1000,1) for v in cube],
                        phases=[line for line in output.splitlines() if " s   " in line],stop=next((x for x in output.splitlines() if x.startswith(("Turn stalled","Grip","No cube","Timed out","Water","Lost","Rack not"))),None))
        if not passed:
            raise RuntimeError(f"{case} failed, final cube {cube}\n{output}")
        finish = next((line for line in output.splitlines() if line.endswith(" s   hold")), "")
        print(f"{case}: PASS  cube {[round(v, 4) for v in cube]}  {finish}", flush=True)
        return {"case": case, "sweep":sweep,
                "events":[line for line in output.splitlines() if " s   " in line], "outcome": "in Habitat" if finish else "expected stop",
                "cube_xy_mm": [round(v*1000,1) for v in cube[:2]],
                "finish_s": float(finish.split(" s   hold")[0].split()[-1]) if finish else None}
    finally:
        closing.set()
        if governor:
            transport.join(timeout=2)


if __name__ == "__main__":
    if Path(__file__).stem == "december_observer":
        observe()
    else:
        import argparse
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("--webots", default=WEBOTS)
        parser.add_argument("--case", choices=CASES, action="append")
        args = parser.parse_args()
        with tempfile.TemporaryDirectory(prefix="december-check-") as directory:
            folder = Path(directory)
            world = setup(folder)
            for name in args.case or CASES:
                run_case(name, folder, world, args.webots)
