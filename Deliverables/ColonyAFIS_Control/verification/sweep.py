"""Conservative, planar footprint checks from independent observer samples."""
from colony.arena import footprint,overlaps,SOURCES
from colony.prototype import G
import math
def boxes(extension,optical=0):
    x=G['jaw_x_mm']
    s=x+G['sonar_lead_mm']
    y=G['jaw_home_mm']+extension
    tail=G['tail_home_mm']+extension
    b=G['battery_x_mm']
    return [(b-31,b+31,-48,48),(-32,32,-73,73),(-4,142,-52,52),
        (120,162,-45,15),(s-32,s+30,39,66),(x-8,x+8,tail,y-48),
        (x-39,x+39,y-72,y+14),(x-11,x+11,y+optical-12,y+optical+12)]
def assess(samples,optical=0):
    zones=[footprint((u*1000,0,1,0),(-100,100,-100,100)) for u in SOURCES]
    clearance=999
    starts={}
    visits=[]
    dual=0
    for t,pos,_,c,s,extension in samples:
        parts=[footprint((pos[0]*1000,pos[1]*1000,c,s),b) for b in boxes(extension,optical)]
        clearance=min(clearance,min(min(650-abs(x),550-abs(y)) for p in parts for x,y in p))
        for i,z in enumerate(zones,1):
            if any(overlaps(z,p) for p in parts): starts.setdefault(i,t)
            elif i in starts: visits.append([i,starts.pop(i),t])
        dual+=len(starts)>1
    visits.extend([k,v,t] for k,v in starts.items())
    return dict(boundary_mm=round(clearance,2),dual_samples=dual,visits=visits,
                longest_s=round(max([b-a for _,a,b in visits] or [0]),3))
