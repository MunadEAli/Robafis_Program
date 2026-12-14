"""Export four perspectives from the running Webots model."""
import math, os, sys, tempfile, subprocess, shutil
from pathlib import Path
def render():
    from controller import Supervisor
    sim=Supervisor()
    view=sim.getFromDef("PHOTO")
    out=Path(os.environ["PHOTO_DIR"])
    for side in (-1,1):
        m=sim.getDevice("jaw "+str(side))
        m.setPosition(side*.30)
        m.setVelocity(.15)
    rack=sim.getDevice("rack")
    rack.setPosition(.055)
    rack.setVelocity(.024)
    sim.step(2800)
    for name,target,eye in [
        ("overhead",(.045,.018,.04),(.045,.018,.91)),
        ("side",(.05,0,.06),(.07,.53,.18)),
        ("geared",(.05,0,.06),(-.06,-.55,.21)),
        ("gripper",(.093,.106,.035),(.224,.364,.194))]:
        a,b,c=[t-e for t,e in zip(target,eye)]
        yaw=math.atan2(b,a)/2 if a or b else math.pi/4
        pitch=math.atan2(-c,math.hypot(a,b))/2
        q=[-math.sin(yaw)*math.sin(pitch),math.cos(yaw)*math.sin(pitch),math.sin(yaw)*math.cos(pitch)]
        norm=math.hypot(*q)
        view.getField("orientation").setSFRotation([n/norm for n in q]+[2*math.acos(math.cos(yaw)*math.cos(pitch))])
        view.getField("position").setSFVec3f(list(eye))
        sim.step(640)
        sim.exportImage(str(out/(name+'.png')),100)
        sim.step(320)
    sim.simulationQuit(0)
if __name__=="__main__":
    if os.getenv("PHOTO_DIR"):render()
    else:
        import december
        with tempfile.TemporaryDirectory() as td:
            d=Path(td)
            w=december.setup(d).replace('Viewpoint {','DEF PHOTO Viewpoint {').replace('translation 0.143 0.44 .0008','translation 0 0 .0008').replace('rotation 0 0 1 -1.570796327','rotation 0 0 1 0',1)
            import re
            w=re.sub(r'(?:Camera|RangeFinder) \{[^}]*\}', '',w)
            w=w.replace('translation 0 0 .015' ,'translation -.45 -.4 .015')
            path=d/'worlds/views.wbt'
            path.write_text(w)
            shutil.copyfile(__file__,d/'controllers/as_built_drive/as_built_drive.py')
            out=december.ROOT/'reports/views'
            out.mkdir(parents=True,exist_ok=True)
            subprocess.run([december.WEBOTS,'--batch','--mode=fast','--stdout','--stderr',str(path)],env=dict(os.environ,PHOTO_DIR=str(out)),timeout=60,check=True)
