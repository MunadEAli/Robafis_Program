"""Run and compare short A4 trials on Webots or the USB MegaPi."""
import argparse
import hashlib
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import statistics

import megapi
import usb_mission

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
BENCH = PROJECT.parents[1] / "Codes" / "Test"
RESULTS = BENCH / "logs" / "comparison"
WEBOTS = Path("/Applications/Webots R2025b.app/Contents/MacOS/webots")
NAMES = {"straight": "Straight drive", "line": "Follow stripe"}


PROFILE = HERE / "drive_profile.json"


def load_profile(path=PROFILE):
    data = json.loads(path.read_text())
    for key in ("left_ticks_per_second", "right_ticks_per_second"):
        value = data.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not 0 < value <= 950:
            raise ValueError(f"{path.name}: {key} must be a positive rate within the simulated motor range (950 ticks/s).")
    return data


def simulated(task, fast, profile=None, *, offset=0, heading=0, duration=700, surface='stripe', plant=None):
    if profile is None:
        profile = load_profile()
    if not WEBOTS.is_file():
        raise ValueError(f"Webots is missing from {WEBOTS}.")
    if duration<5 or duration%5 or duration>20000: raise ValueError("Use 5 ms increments up to 20000 ms")
    with tempfile.TemporaryDirectory(prefix="colony-bench-") as tmp:
        folder = Path(tmp)
        controller = folder / "controllers" / "webots_trial"
        controller.mkdir(parents=True)
        shutil.copy(HERE / "webots_trial.py", controller)
        (controller / "runtime.ini").write_text(f"[python]\nCOMMAND = {sys.executable}\n")
        if task != "direct":
            subprocess.run(["/usr/bin/clang++", "-std=c++17", "-dynamiclib", "-O2",
                            "-I", str(BENCH / "include"), "-I", str(BENCH / "src"),
                            str(HERE / "follower.cpp"), "-o", str(folder / "follower.dylib")], check=True)
        world = (PROJECT / "worlds/current_robot.wbt").read_text()
        # Keep the as-built chassis and contact model. Substitute the A4 bench for the mission props.
        floor_end = world.index('\nShape {\n appearance PBRAppearance { baseColorMap')
        robot_start = world.index('DEF CHASSIS Robot {')
        sheet = """
Transform { translation 0 0 .0003 children [ Shape {
  appearance PBRAppearance { baseColor .97 .97 .97 metalness 0 }
  geometry Box { size .297 .210 .0002 } } ] }
Transform { translation 0 -.008 .0006 children [ Shape {
  appearance PBRAppearance { baseColor .01 .01 .01 metalness 0 }
  geometry Box { size .297 .010 .0002 } } ] }
"""
        world = world[:floor_end] + "\n" + sheet + world[robot_start:]
        config=json.loads((PROJECT/"colony/prototype.json").read_text())
        start=" ".join(f"{n*.001:.8g}" for n in config["route"]["start"])
        if duration>700:
            world=world.replace(".297 .210","1.29 .210").replace(".297 .010","1.29 .010")
        if duration>700:
            # Leave room for the full selected time at nominal speed plus coasting.
            half=max(.645,duration*.00032+.25)
            world=world.replace("1.29 .210",f"{2*half} .210").replace("1.29 .010",f"{2*half} .010")
            world=world.replace("size 1.3 1.1 0.02",f"size {2*half+.4} 1.1 0.02")
            if surface=="break":
                world=world.replace("0 -.008 .0006",f"{(.03-half)/2} -.008 .0006").replace(f"{2*half} .010",f"{half+.03} .010")
        if surface in ("junction","wide"):
            width=.01 if surface=="junction" else .47
            paint=f"Pose {{ translation {.03+width/2} 0 .0007 children [ Shape {{ appearance PBRAppearance {{ baseColor .01 .01 .01 }} geometry Box {{ size {width} .20 .0002 }} }} ] }}"
            world=world.replace("DEF CHASSIS",paint+"\nDEF CHASSIS")
        if surface=="gap": world=world.replace(".01 .01 .01 metalness", ".97 .97 .97 metalness")
        if surface=="black": world=world.replace(" .010 .0002", " .180 .0002")
        for old, new in [
            ('controller "as_built_drive"', 'controller "webots_trial"'),
            (f'translation {start} .0008', f'translation -.205 {offset/1000} .0008'),
            ('rotation 0 0 1 -1.570796327', f'rotation 0 0 1 {math.radians(heading)}'),
            ('basicTimeStep 8', 'basicTimeStep 5'),

            ('ColonyAFIS | 12 December chassis | Water to Habitat', 'ColonyAFIS | A4 bench comparison'),
        ]:
            if old not in world:
                raise ValueError(f"The chassis world has changed. Check the A4 scene setting {old}.")
            world = world.replace(old, new, 2 if old.startswith("maxVelocity") else 1)
        path = folder / "worlds" / "A4.wbt"
        path.parent.mkdir()
        path.write_text(world)
        result = folder / "trial.json"
        env = dict(os.environ, MODEL_ROOT=str(PROJECT), TRIAL_MS=str(duration), SURFACE=surface, PLANT=json.dumps(plant or {}), BENCH_TASK=task, BENCH_RESULT=str(result), BENCH_DRIVE_PROFILE=json.dumps(profile))
        subprocess.run([str(WEBOTS), "--batch", "--mode=" + ("fast" if fast else "realtime"),
                        "--stdout", "--stderr", str(path)], env=env, check=True, timeout=90)
        if not result.exists():
            raise ValueError("Webots closed before the test finished.")
        measurement = json.loads(result.read_text())
        measurement.update(start_mm_deg=[offset,heading],surface=surface,plant=plant or {})
        measurement["drive_profile"] = profile
        return measurement


def measured_offset():
    while True:
        answer = input("Optional measured axle offset in mm (+ left, - right), or Return to skip > ").strip()
        if not answer:
            return None
        try:
            offset = float(answer.replace(",", "."))
            if math.isfinite(offset):
                return offset
        except ValueError:
            pass
        print("Enter a signed number in millimetres.")


def save(task, mode, result):
    RESULTS.mkdir(parents=True, exist_ok=True)
    now = datetime.now().astimezone()
    record = dict(result, time=now.isoformat(timespec="seconds"), task=task, mode=mode)
    record["source_sha256"]={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in
        (PROJECT/"colony/prototype.json", PROJECT/"worlds/current_robot.wbt", BENCH/"firmware/manifest.json", HERE/"follower.cpp", BENCH/"include/config.h", PROFILE, HERE/"delivery_profile.json") if f.exists()}
    name = f"{now:%Y%m%d-%H%M%S-%f}-{task}-{mode}.json"
    with tempfile.NamedTemporaryFile(mode="w", dir=RESULTS, delete=False) as handle:
        json.dump(record, handle, indent=2)
    Path(handle.name).replace(RESULTS / name)


def compare(task):
    print(f"\n{NAMES.get(task, "Direct power diagnostic")}   |   Latest runs   |   Forward encoder ticks")
    print(f"{'Mode':<13} {'ms':>5} {'Left':>6} {'Right':>6} {'On edge':>9} {'Offset mm':>10}   Outcome")
    for mode in ("simulation", "real"):
        path = next(iter(sorted(RESULTS.glob(f"*-{task}-{mode}.json"), reverse=True)), None)
        if not path:
            print(f"{mode:<13}   No saved run")
            continue
        r = json.loads(path.read_text())
        edge = "—" if r["edge_pct"] is None else f'{r["edge_pct"]}%'
        offset = "—" if r["offset_mm"] is None else f'{r["offset_mm"]:+.1f}'
        print(f'{mode:<13} {r["ms"]:>5} {r["left"]:>6} {r["right"]:>6} {edge:>9} {offset:>10}   {r["outcome"]}  ({r["time"]})')
        print("  " + r.get("settings", "Historical trial (different controller settings)"))
        if min(r["left"], r["right"]) <= 0:
            print("  Check motion and wheel direction. Both wheels should register forward travel.")
    print("Offset is the change in axle-centre position across the stripe. Negative means right.\n")


def calibration():
    print("\nWheel calibration at PWM 140 (direct drive)")
    candidates = []
    for path in sorted(RESULTS.glob("*-direct-real.json")):
        record = json.loads(path.read_text())
        if (record.get("outcome") == "timed stop" and 690 <= record["ms"] <= 715
                and min(record["left"], record["right"]) > 0):
            candidates.append((path.name, record))
    if not candidates:
        print("No completed forward trials yet. Use option B on the same surface and battery pack.")
        return
    print("Up to three most recent completed forward runs. Use runs from the same setup.")
    recent = candidates[-3:]
    for name, run in recent:
        print(f"  {name}   L {run['left']} / R {run['right']} ticks in {run['ms']} ms")
    for wheel in ("left", "right"):
        rates = [1000 * r[wheel] / r["ms"] for _, r in recent]
        print(f"  {wheel.title()} median effective rate: {statistics.median(rates):.1f} ticks/s "
              f"(range {min(rates):.1f}–{max(rates):.1f})")
    print(f"To try measured values in Webots, edit {PROFILE}. Each simulation saves its input rates.")


def trial(task, mode, fast=False):
    if mode == "simulation":
        print("Opening the Webots A4 trial...", flush=True)
        result = simulated(task, fast)
    else:
        print("Mark the axle centre at the start if you want to measure sideways drift. Ctrl+C stops the trial.")
        transcript = []
        try:
            result = megapi.run(task, transcript=transcript)
        except (OSError, ValueError, KeyboardInterrupt, EOFError) as error:
            if transcript:
                failure_dir = RESULTS / "failed"
                try:
                    failure_dir.mkdir(parents=True, exist_ok=True)
                    with tempfile.NamedTemporaryFile(
                        mode="w", encoding="utf-8", prefix=f"{task}-", suffix=".json",
                        dir=failure_dir, delete=False,
                    ) as record:
                        json.dump({
                            "time": datetime.now().astimezone().isoformat(timespec="seconds"),
                            "task": task, "error": str(error) or type(error).__name__,
                            "notes": getattr(error, "__notes__", []), "trace": transcript,
                        }, record, indent=2)
                    print(f"Incomplete trial recorded in {record.name}")
                except OSError as save_error:
                    error.add_note(f"Saving the USB transcript failed: {save_error}")
            raise
        try:
            result["offset_mm"] = measured_offset()
        except (KeyboardInterrupt, EOFError):
            print("\nKeeping the encoder result without a manual offset.")
    save(task, mode, result)
    print(f"Run saved in {RESULTS}")
    compare(task)


def compare_delivery():
    print("\nD2 Water → Habitat   |   Latest delivery attempts")
    sim = next(iter(sorted(RESULTS.glob("*-delivery-simulation.json"), reverse=True)), None)
    if sim:
        row=json.loads(sim.read_text())
        print(f"Webots   {row['outcome']}   cube centre (mm) {row.get('cube_xy_mm','—')}   {row['time']}")
    else:
        print("Webots   Run option V to record a delivery.")
    real = next(iter(sorted((BENCH/"logs"/"delivery").glob("*.jsonl"),reverse=True)),None)
    if real:
        rows=[json.loads(line) for line in real.read_text().splitlines() if line.strip()]
        last=rows[-1] if rows else {}
        print(f"MegaPi   {last.get('event','incomplete')}   {last.get('reason','')}   {real.name}")
    else:
        print("MegaPi   Awaiting the first physical delivery.")
    print("Habitat centre (225, 375) mm in the simulation's arena coordinates.")


def offline_checks():
    for script in ("generate.py","interlocks.py","bench.py"):
        subprocess.run([sys.executable, "-B", str(PROJECT/"verification"/script)]
                       + (["--check"] if script=="generate.py" else []),check=True)


def delivery(mode,case="nominal"):
    if mode == "delivery-real":
        usb_mission.run(BENCH, load_profile(),empty_test=case=="empty")
    elif mode == "delivery-inspect":
        usb_mission.inspect()
    else:
        sys.path.insert(0,str(PROJECT/"verification"))
        import delivery_usb
        task="delivery" if case=="nominal" else case
        folder=RESULTS/"traces"/datetime.now().astimezone().strftime("%Y%m%d-%H%M%S-%f")
        old=os.environ.get("COLONY_REPORT")
        os.environ["COLONY_REPORT"]=str(folder)
        try:
            result = delivery_usb.run([case], visible=True)[0]
        except (RuntimeError, OSError, subprocess.SubprocessError) as error:
            save(task,"simulation",dict(outcome=str(error).splitlines()[0],trace_dir=str(folder)))
            raise ValueError(str(error)) from error
        finally:
            if old is None: os.environ.pop("COLONY_REPORT",None)
            else: os.environ["COLONY_REPORT"]=old
        result["trace_dir"]=str(folder)
        save(task,"simulation",result)
        print(result.get("outcome") or result.get("stop") or result.get("placed"),folder)
        if case=="nominal":compare_delivery()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["simulation", "real", "compare", "sensor", "calibration", "offline", "delivery-real", "delivery-webots", "delivery-inspect"])
    parser.add_argument("--test", choices=[*NAMES, "direct"], default="straight")
    parser.add_argument("--fast", action="store_true", help="Run Webots faster than real time")
    args = parser.parse_args()
    if args.mode and args.mode.startswith("delivery-"):
        delivery(args.mode)
        return
    if args.mode == "offline":
        offline_checks()
        return
    if args.mode == "sensor":
        megapi.check_sensor()
        return
    if args.mode == "calibration":
        calibration()
        return
    if args.mode == "compare":
        compare(args.test)
        compare_delivery()
        return
    if args.mode:
        trial(args.test, args.mode, args.fast)
        return
    actions = {"1": ("straight", "simulation"), "2": ("straight", "real"),
               "3": ("line", "simulation"), "4": ("line", "real")}
    while True:
        print("""
ColonyAFIS                       Webots              Real robot
Straight and stop                1                   2
Follow the stripe                3                   4
Stationary pickup and return     S                   hw_team (guide)
Water to Habitat                 V                   D
Empty D2                         E                   X

Webots assumes aligned optics and working IMU. P tests the reported 30 mm offset.
5 Compare    6 Governor rehearsal    8 Offline checks    Q Quit
Hardware tools    7 Stripe   I Sensors   J Jaw jog   U Firmware   B Drift   9 Rates""")
        choice = input("Choose > ").strip().lower()
        try:
            if choice in actions:
                trial(*actions[choice])
            elif choice in ("s","p","e","x"):
                delivery("delivery-real" if choice=="x" else "delivery-webots",
                         {"s":"stationary","p":"photo","e":"empty","x":"empty"}[choice])
            elif choice == "b":
                trial("direct", "real")
            elif choice == "5":
                for task in NAMES:
                    compare(task)
                compare_delivery()
            elif choice == "6":
                subprocess.run([str(PROJECT / "Open Simulation.command")], check=True)
            elif choice == "7":
                megapi.check_sensor()
            elif choice == "8":
                offline_checks()
            elif choice == "9":
                calibration()
            elif choice in ("d","v","i"):
                delivery({"d":"delivery-real","v":"delivery-webots","i":"delivery-inspect"}[choice])
            elif choice == "j":
                usb_mission.inspect(jog=True)
            elif choice == "u":
                usb_mission.install_firmware(BENCH)
            elif choice == "q":
                return
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            print(error)
            for note in getattr(error, "__notes__", []):
                print(note)
        except KeyboardInterrupt:
            print("\nTrial interrupted.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        sys.exit(str(error))
    except (KeyboardInterrupt, EOFError):
        sys.exit(1)
