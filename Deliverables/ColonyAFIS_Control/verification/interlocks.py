"""Offline interlock checks with no device access."""
from pathlib import Path
import sys
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root),str(root/'bench_compare')]
from usb_mission import MissionDrive
from colony.prototype import Motor,Eyes,G,A
from colony.december import Delivery
from verification.sweep import boxes
import math
p=dict(wheel_radius_mm=32,wheel_track_mm=128,rack_stroke_mm=143,wheel_ticks_per_rev=373,
       sonar_left_mm=66,jaw_forward_mm=80,jaw_home_left_mm=83,sonar_to_jaws_forward_mm=80,
       sonar_max_mm=220,optical_to_jaws_mm=0,rack_ticks_out=800,gyro_z_sign=1,rack_pwm_cap=100)
sample=dict(tick=0,left=0,right=0,rack=0,jaw_state=1,gyro_ok=1,gz=0,sonar=0,colour_seq=1,colour_status=0)
for change in [dict(gyro_ok=0),dict(tick=250),dict(tick=0),dict(jaw_state=0),dict(rack=845)]:
    try: MissionDrive(p,sample,[490,420],0).update(sample|dict(tick=40)|change)
    except ValueError:pass
    else:raise AssertionError(change)
for stalled in [True,False]:
    d=MissionDrive(p,sample,[490,420],0)
    d.mission.enter("extend",0)
    d.mission.stroke=.05
    for i in range(1,310):
        action,pwm=d.update(sample|dict(tick=i*40,rack=0 if stalled else 280,colour_status=1,colour_kind=2))
        if action['phase']=='fault':break
    assert action['phase']=='fault' and not any(pwm)
    assert ("progress" if stalled else "Timed out") in action['fault_reason']
    assert not any(d.update(sample|dict(tick=(i+1)*40))[1])
e=Eyes()
assert e.read(0,lambda x,y:abs(y+13)<=5)==[False,False]
assert e.read(10,lambda x,y:True)==[False,False] and all(e.read(20,lambda x,y:True))
m=Motor(0,490)
assert m.step(4,20)==0 and m.step(140,100)>0 and m.step(-140,10)>0 and m.step(-140,100)<0
for offset in [0,G['photo_optical_mm']]:
    for s in [0,94,A['stroke_mm']]:
        b=boxes(s,offset)
        print('head, travel, width, radius mm',offset,s,round(max(t[3] for t in b)-min(t[2] for t in b),1),round(max(math.hypot(x,y) for t in b for x in t[:2] for y in t[2:]),1))
print('PASS gyro, timing, references, stalls, repeated colour, latch, gap, latency and reversal')
d=MissionDrive(p,sample,[490,420],0)
d.mission.enter("face_deposit",0)
for i in range(1,24):
    action,pwm=d.update(sample|dict(tick=i*40))
assert action['phase']=='fault' and action['fault_reason'].startswith('Turn stalled') and not any(pwm)
print('PASS frozen gyro')
