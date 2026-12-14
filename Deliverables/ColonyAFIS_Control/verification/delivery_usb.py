"""Exercise the USB mission controller against the December Webots chassis and cube referee."""

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def control():
    from controller import Supervisor

    sources = Path(os.environ["COLONY_MISSION_PROJECT"])
    sys.path[:0] = [
        str(sources / "bench_compare"),
        str(sources / "controllers/robot_link"),
        str(sources),
    ]
    from usb_mission import MissionDrive, validated, telemetry
    from colony.prototype import A,C,G,TPR,Motor,RACK_SPEED
    from colony.december import OPEN, CLOSED
    from robot_link import Devices

    robot = Supervisor()
    d = Devices(robot, december=True)
    case=os.getenv("COLONY_CASE")
    desk=json.loads(os.getenv('COLONY_DESK_SETTINGS','{}'))
    scale=[{'normal':1,'half power':.5,'off':0}[desk.get(k,'normal')] for k in ('motorL','motorR')]
    # This fixture represents the simulated linkage and optical electronics only.
    profile = validated(
        dict(
            dc_jaws_4b_confirmed=True,
            geometry_verified=True, simulation_only=True, wheel_dead_pwm=desk.get("dead_pwm",C["plant"]["dead_pwm"]),
            jaw_forward_mm=G["jaw_x_mm"],
            left_ticks_per_rev=TPR[0]*math.tau,right_ticks_per_rev=TPR[1]*math.tau,
            gyro_z_sign=1,
            sonar_port=6,
            wheel_radius_mm=G['radius_mm'],
            wheel_track_mm=G['track_mm'],
            wheel_ticks_per_rev=A['shaft_ticks'],
            rack_stroke_mm=A['stroke_mm'],
            rack_ticks_out=A['ticks'],
            jaw_close_ms=1800 if case=='short-close' else A['jaw_ms'],
            jaw_open_ms=A['jaw_ms'],
            sonar_max_mm=C['echo']['max_mm'],
            optical_to_jaws_mm=G["photo_optical_mm" if case=="photo" else "rehearsal_optical_mm"],
            sonar_left_mm=G['sonar_left_mm'],
            jaw_home_left_mm=G['jaw_home_mm'],
            sonar_to_jaws_forward_mm=G['sonar_lead_mm'],
            rack_pwm_to_encoder_sign=1,
            rack_pwm_cap=100,
            jaw_pwm_cap=A['jaw_pwm'],
            empty_rgb_over_clear=[v/C['light']['background'][3] for v in C['light']['background'][:3]],
            colour_tolerance=1,
        )
    )
    gear = robot.getFromDef("UPPER_GEAR").getField("rotation")
    d.drive(dict(wheel_rad_s=[0, 0], rack_m=0, jaw_rad=OPEN))
    for _ in range(25):
        robot.step(40)
        d.sample(robot.getTime())
    history = []
    jaw_state, jaw_start = 1, 0
    def frame():
        s=d.sample(robot.getTime())
        left,right=[round(-a*k) for a,k in zip(s["wheel_rad"],TPR)]
        tick=round(robot.getTime()*1000)
        eye=d.optical
        data=[tick,left,right,round(s["rack_m"]*1000/A["stroke_mm"]*A["ticks"]),
              jaw_state,round(s["sonar_m"]*1000),*eye.raw,eye.valid,1,
              round(math.degrees(s["gyro_rad_s"][2])*65.5),1,eye.seq,eye.kind]
        gear.setSFRotation([0, 1, 0, -s["wheel_rad"][1] % math.tau])
        if desk.get("sonar")=="no echo":data[5]=0
        if desk.get("gyro")=="missing":data[13]=0
        if desk.get("gyro")=="frozen":data[12]=0
        if desk.get("colour")=="invalid":data[10]=0
        raw = "S2," + ",".join(map(str, data))
        history.append(raw)
        return telemetry(raw)

    with (sources / "bench_compare/drive_profile.json").open() as settings:
        rates = json.load(settings)
    gains = [rates["left_ticks_per_second"], rates["right_ticks_per_second"]]
    if desk:gains=[desk["left"],desk["right"]]
    model={k:desk[k] for k in ('power','tau_ms','start_ms','stop_ms','reversal_ms','dead_pwm') if k in desk}
    plant=[Motor(i,g,**model) for i,g in enumerate(gains)]
    initial=frame()
    if not initial["gyro_ok"]:raise RuntimeError("Gyro missing before simulated motion")
    drive=MissionDrive(profile,initial,gains,0)
    if case=="stationary":
        from colony.prototype import R
        m=drive.mission
        m.x,m.y,m.heading=G["jaw_x_mm"]/1000,R["scan_y"]/1000,math.pi
        m.stroke=m.drop_stroke=m.y-m.grip_y
        m.enter("extend",0)
    if drive.colour(initial)!="Empty":
        raise RuntimeError(f"Optical blank rejected before simulated motion: {initial}")
    last = None
    while robot.step(40) != -1:
        tick = round(robot.getTime() * 1000)
        if jaw_state == 2 and tick - jaw_start >= profile["jaw_close_ms"]:
            jaw_state = 3
        if jaw_state == 4 and tick - jaw_start >= profile["jaw_open_ms"]:
            jaw_state = 5
        row = frame()
        action, pwm = drive.update(row)
        if case=="stationary":
            if any(pwm[:2]):raise RuntimeError("Stationary test commanded wheels")
            if action["phase"]=="turn_home":
                drive.mission.enter("extend_at_habitat",drive.time)
        phase = action["phase"]
        if os.getenv("COLONY_REPORT"):
            out=Path(os.environ["COLONY_REPORT"])
            out.mkdir(parents=True,exist_ok=True)
            with (out/(case+".jsonl")).open("w" if last is None else "a") as log:
                print(json.dumps(dict(sensor=row,pwm=pwm,phase=phase,action=action,light=d.optical.raw)),file=log)
        if phase != last:
            print("Observation", row, action["estimate_m"],flush=True)
            print(f"USB mission {robot.getTime():.2f} s   {phase}", flush=True)
            robot.setLabel(1, phase.replace("_", " "), 0.03, 0.86, 0.05, 0xFFFFFF, 0, "Arial")
            last = phase
        if phase in ("hold", "fault"):
            d.hold()
            # Preserve the measured virtual-device traffic for a host-protocol replay.
            if os.environ.get("COLONY_USB_REPLAY"):
                Path(os.environ["COLONY_USB_REPLAY"]).write_text(
                    json.dumps(dict(profile=profile, frames=history))
                )

            print(action["fault_reason"] or "Delivery completed", flush=True)
            return
        for motor,p,m,factor in zip(d.wheels,pwm,plant,scale): motor.setVelocity(m.step(-p*factor,40))
        # Mechanical stops at full stroke and at the two jaw limits.
        rack_pwm, jaw_command = pwm[2:]
        if desk.get("rack")=="stalled":rack_pwm=0
        if jaw_command == 1 and jaw_state == 1:
            jaw_state, jaw_start = 2, tick
        elif jaw_command == -1 and jaw_state == 3:
            jaw_state, jaw_start = 4, tick

        def axis(motor, power, high, low, measured, velocity):
            motor.setPosition(high if power > 0 else low if power < 0 else measured)
            motor.setVelocity(velocity if power else 0)

        axis(d.rack, rack_pwm, drive.stroke, 0, row["rack"] / profile["rack_ticks_out"] * drive.stroke, RACK_SPEED * abs(rack_pwm) / 100)
        for sign, motor in zip((-1, 1), d.jaws):
            if desk.get("jaw")=="no closure" and jaw_state==2:
                motor.setVelocity(0)
            elif jaw_state in (2, 4):
                motor.setPosition(sign * (CLOSED if jaw_state == 2 else OPEN))
                motor.setVelocity(.39*1000/A["jaw_ms"])
            elif jaw_state != 1:
                motor.setVelocity(0)  # Keep opening to the initial reference before the first grasp.


def run(cases, visible=False):
    import december

    with tempfile.TemporaryDirectory(prefix="usb-mission-") as tmp:
        folder = Path(tmp)
        world = december.setup(folder)
        shutil.copyfile(__file__, folder / "controllers/as_built_drive/as_built_drive.py")
        previous = os.environ.get("COLONY_MISSION_PROJECT")
        os.environ["COLONY_MISSION_PROJECT"] = str(ROOT)
        results = []
        try:
            for name in cases:
                results.append(
                    december.run_case(name, folder, world, december.WEBOTS, realtime=visible)
                )
        finally:
            if previous is None:
                del os.environ["COLONY_MISSION_PROJECT"]
            else:
                os.environ["COLONY_MISSION_PROJECT"] = previous
        return results


if __name__ == "__main__":
    if Path(__file__).stem == "as_built_drive":
        control()
    else:
        ap = argparse.ArgumentParser(description=__doc__)
        ap.add_argument("--visible", action="store_true")
        ap.add_argument(
            "--case", choices=("nominal", "shifted", "empty", "wrong-colour","stationary","photo"), action="append"
        )
        args = ap.parse_args()
        run(args.case or ("nominal", "shifted", "empty", "wrong-colour"), args.visible)
