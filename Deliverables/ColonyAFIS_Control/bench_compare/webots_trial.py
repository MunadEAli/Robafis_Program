"""Measure the current Webots chassis on a virtual A4 stripe."""
import ctypes
import json
import math
import os
from pathlib import Path

from controller import Supervisor
import sys
sys.path.insert(0,os.environ["MODEL_ROOT"])
from colony.prototype import Motor, Eyes, TPR, C

# Same dimensions used to draw the sheet and stripe in the trial world.
STRIPE_Y = -0.008
HALF_WIDTH = 0.005
HALF_LENGTH = 0.1485
TICKS_PER_RAD = 8 * 46.67 / math.tau
# Floor measurements at PWM 140 from the team's Codes/Test/include/config.h.



def main():
    profile = json.loads(os.environ["BENCH_DRIVE_PROFILE"])
    motors=[Motor(i,profile[k+"_ticks_per_second"],**json.loads(os.environ["PLANT"])) for i,k in enumerate(("left","right"))]
    duration=int(os.environ["TRIAL_MS"])
    desk=json.loads(os.getenv('COLONY_DESK_SETTINGS','{}'))
    stream=Path(os.environ['COLONY_DESK_DIR'])/'live.jsonl' if desk else None
    scale=[{'normal':1,'half power':.5,'off':0}[desk.get(k,'normal')] for k in ('motorL','motorR')]
    for key in ('spot_mm','latency_ms','period_ms'):
        if key in desk:C['eyes'][key]=desk[key]
    sensor_pair=Eyes()
    surface=os.environ["SURFACE"]
    commands=[]
    stop=0
    crossed=0
    robot = Supervisor()
    dt = int(robot.getBasicTimeStep())
    body = robot.getSelf()
    wheels = [robot.getDevice(side + " drive") for side in ("left", "right")]
    enc = [robot.getDevice(side + " encoder") for side in ("left", "right")]
    for motor, sensor in zip(wheels, enc):
        motor.setPosition(float("inf"))
        motor.setVelocity(0)
        sensor.enable(dt)
    task = os.environ["BENCH_TASK"]
    result_file = Path(os.environ["BENCH_RESULT"])
    gear = robot.getFromDef("UPPER_GEAR").getField("rotation")
    robot.setLabel(0, "A4   |   " + task.upper(), .03, .82, .05, 0xffffff, 0, "Arial")
    robot.step(1000)
    origin = body.getPosition()
    zero = [sensor.getValue() for sensor in enc]
    samples = []
    output = (ctypes.c_int * 2)()
    if task != "direct":
        lib = ctypes.CDLL(str(result_file.parent / "follower.dylib"))
        lib.select_preset(int(desk.get("linePreset",1)))
        lib.begin_trial(duration)
        lib.trim.restype=ctypes.c_float
    on_edge = 0
    peak = 0
    for ms in range(0, duration+1, dt):
        pos, rot = body.getPosition(), body.getOrientation()
        def stripe(x,y):
            u=pos[0]+(rot[0]*x+rot[1]*y)*.001
            w=pos[1]+(rot[3]*x+rot[4]*y)*.001
            if surface=="break" and u>.03:return False
            if surface in ("junction","wide") and .03<u<(.04 if surface=="junction" else .50):return abs(w)<.10
            return surface!="gap" and abs(u)<=(max(.645,duration*.00032+.25) if duration>700 else HALF_LENGTH) and abs(w-STRIPE_Y)<=(.09 if surface=="black" else HALF_WIDTH)
        eyes=sensor_pair.read(ms,stripe,contrast=desk.get('contrast',1))
        eye_mode=desk.get('eyes')
        if eye_mode=='swapped':eyes=eyes[::-1]
        if eye_mode in ('black','white'):eyes=[eye_mode=='black']*2
        ticks=[round((sensor.getValue()-start)*scale) for sensor,start,scale in zip(enc,zero,TPR)]
        offset = (pos[1] - origin[1]) * 1000
        peak = max(peak, abs(offset))
        gear.setSFRotation([0, 1, 0, -enc[1].getValue() % math.tau])
        samples.append([ms, *ticks, *eyes, round(offset, 2)])
        if ms == duration:
            break
        if eyes == [False, True]: crossed+=dt
        if eyes == [True, False]:
            on_edge += dt
        if task != "direct":
            lib.steer(2 if task=="balanced" else int(task == "line"), ms, *eyes, *ticks, output)
            pwm = list(output)
            if task=="line": stop=lib.stop_code()
            if stop: break
        else:
            pwm = [int(desk.get('pwm',140))]*2
        commands.append([ms,*pwm,*([lib.trim(i) for i in range(2)] if task!="direct" else [])])
        if stream and ms%40==0:
            with stream.open('a') as log:
                print(json.dumps(dict(ms=ms,left=ticks[0],right=ticks[1],eyes=eyes,pwm=pwm,heading=math.degrees(math.atan2(rot[3],rot[0])),offset_mm=round(offset,2))),file=log)
        for motor,request,plant,factor in zip(wheels,pwm,motors,scale):
            motor.setVelocity(plant.step(request*factor,dt))
        if robot.step(dt)==-1:return
    command_pos=body.getPosition()
    for _ in range(500//dt):
        for motor,plant in zip(wheels,motors): motor.setVelocity(plant.step(0,dt))
        robot.step(dt)
    for motor in wheels: motor.setVelocity(0)
    command_offset=offset
    final=body.getPosition()
    offset = (body.getPosition()[1] - origin[1]) * 1000
    result = dict(ms=ms, left=ticks[0], right=ticks[1], offset_mm=round(offset, 1),
                  command_offset_mm=round(command_offset, 1), peak_mm=round(peak, 1), edge_pct=round(100 * on_edge / max(ms,1)) if task == "line" else None,
                  outcome={2:"NO_LINE",3:"LINE_LOST",4:"BLACK_TOO_LONG",5:"TURN_LIMIT"}.get(stop,"timed stop"), trace=samples,
                  pwm_trim=commands,crossed_pct=round(100*crossed/max(ms,1),2),travel_mm=1000*math.dist(origin,final),
                  stop_mm=1000*math.dist(command_pos,final),
                  settings=f"direct PWM {desk.get('pwm',140)}" if task == "direct" else "candidate paired-tick control" if task=="balanced" else f"encoder speed, PWM request 140, preset {desk.get('linePreset',1)}")
    if task=="line":
        followed=lib.occupancy(-1)
        result.update(raw_edge_pct=result["edge_pct"],follow_ms=followed,
                      edge_pct=round(100*lib.occupancy(1)/followed) if followed else None,
                      crossed_pct=round(100*lib.occupancy(3)/followed,2) if followed else None)
    if stream:
        with stream.open('a') as log:
            print(json.dumps(dict(ms=ms,left=ticks[0],right=ticks[1],eyes=eyes,pwm=[0,0],offset_mm=result['command_offset_mm'])),file=log)
    result_file.write_text(json.dumps(result))
    robot.setLabel(1, f"Stopped   |   L {ticks[0]}   R {ticks[1]} ticks   |   offset {offset:+.1f} mm",
                   .03, .89, .04, 0xffffff, 0, "Arial")
    robot.step(1500)
    robot.simulationQuit(0)


if __name__ == "__main__":
    main()
