"""Rebuild the December robot from the archived arena, gear mesh and jaw linkage."""
import math,sys
from pathlib import Path
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root))
from colony.prototype import A,C,G,R,RACK_SPEED
M=C['mass']
blue='.02 .42 .76'
dark='.028 .032 .04'
grey='.28 .29 .34'
metal='.64 .68 .71'
white='.89 .88 .85'

def v(*xyz):
    return ' '.join(f'{a*.001:.8g}' for a in xyz)

def shape(pos,dims,color,axis='',name=''):
    geo='Box { size '+v(*dims)+' }' if len(dims)==3 else 'Cylinder { radius '+v(dims[0])+' height '+v(dims[1])+' subdivision 28 }'
    rotation={'x':'rotation 0 1 0 1.57079633','y':'rotation 1 0 0 1.57079633','':''}[axis]
    if color:
        geo='Shape { appearance PBRAppearance { baseColor '+color+' metalness 0 roughness .55 } geometry '+geo+' }'
    return ('DEF '+name+' ' if name else '')+'Pose { translation '+v(*pos)+' '+rotation+' children [ '+geo+' ] }\n'

def generate(optical=None):
    if optical is None: optical=G['rehearsal_optical_mm']
    lines=(root/'worlds/december08.wbt.in').read_text().splitlines(True)
    def block(i,j):return ''.join(lines[i-1:j])
    x=G['jaw_x_mm']
    s=x+G['sonar_lead_mm']
    b=G['battery_x_mm']
    h=G['jaw_home_mm']-94
    y=G['sonar_left_mm']
    c=C['contact']
    out=block(1,52).replace('8 December','12 December').replace('.218 .49',v(*R['start'])).replace('mass .02','mass '+str(M['cube']))
    out=out.replace('[1.8]',f"[{c['pad']}]").replace('[ .95 ]',f"[{c['tyre']}] forceDependentSlip [{c['slip']}]").replace('[ .025 ]',f"[{c['support']}]")
    out+=block(63,70)+block(89,340)
    out+=shape((b,0,62),(61,95,5),dark,name='BATTERY_TRAY')
    for sign in (-1,1):
        out+=shape((b+29*sign,0,72),(3,95,18),dark)
        out+=shape((b,46*sign,72),(58,3,18),dark)
        out+=shape((36,sign*36,55),(212,12,4),blue)
        for i in range(25): out+=shape((-60+8*i,sign*36,57),(2,.3),dark)
    for i in range(6):
        cy=(i-2.5)*15
        out+=shape((b,cy,72),(7,50),white if i==4 else '.36 .68 .07','x','BATTERY_CELL_'+str(i))
        for sign in (-1,1): out+=shape((b+25*sign,cy,72),(6.7,2),metal,'x')
    out+=shape((58,0,63),(124,102,7),grey,name='DECK')
    out+=shape((78,0,76),(74,91,4),dark,name='MEGAPI')
    for i in range(4):
        cy=-33+i*21
        out+=shape((61,cy,82),(35,18,6),'.1 .13 .13')
        out+=shape((47,cy,88),(8,15,7),white)
        out+=shape((101,cy,94),(17,17,29),dark)
        out+=shape((101,cy,109),(14,14,1),blue if i!=0 else grey)
        out+=shape((98,cy,110),(6,12,1),'.97 .62 .05')
        for px in (31,116):out+=shape((px,cy,72),(2.7,11),metal)
    out+=shape((82,-26,86),(23,29,9),metal)
    out+=shape((86,45,84),(14,14,12),metal)
    # Representative loose leads, visual clearance only.
    for i,col in enumerate(('.76 .02 .02',white,dark,dark)):
        pts=[(46,-26+i*3,89),(23,-32+i*3,124),(0,15+i*3,134),(-58,42+i*3,106),(-64,34+i*3,80)] if i<3 else [(101,30,104),(150,40,112),(185,46,74),(166,46,38)]
        for a,z in zip(pts,pts[1:]):
            dx,dy,dz=[u-t for u,t in zip(z,a)]
            r=math.hypot(dx,dy)
            out+=shape([(u+t)/2 for u,t in zip(z,a)],(1.5,math.dist(a,z)),col).replace(' children',f' rotation {-dy/r} {dx/r} 0 {math.atan2(r,dz)} children')
    for i in range(12):
        out+=shape((20*math.cos(i*math.pi/6),-55.4,93+20*math.sin(i*math.pi/6)),(2.4,.4),grey,"y")
    for a in (-15,15):
        out+=shape((s+a,y+.1,23),(6.7,.4),dark,"y")
    out+=shape((s-23,y-20,58),(72,12,4),blue)
    out+=shape((s,y-20,43),(26,4,30),blue)
    out+=shape((s,y-18,23),(59,3,28),dark)
    for a in (-15,15):out+=shape((s+a,y-8,23),(8,16),metal,'y')
    out+=shape((G['eye_x_mm'],G['eye_y_mm'],G['eye_z_mm']+2),(23,24,3),dark)
    out+=shape((x+44,-32,34),(12.5,63),metal,'x')
    out+=shape((x+9,-32,34),(10,9),dark,'x')
    out+=block(371,375).replace('0.13 ','0.148 ')
    out+=block(376,383).replace('.18 -.015 .029',v(G['eye_x_mm'],G['eye_y_mm'],G['eye_z_mm'])).replace('.175 .066 .025',v(s,y,23)).replace('numberOfRays 7','numberOfRays 31')
    out+=shape((x,-32,44),(23,20,7),grey)
    out+=block(388,388).split('children [')[0].replace('.135 -.027',v(x,h)).replace('.072',v(A['stroke_mm'])).replace('.065',str(RACK_SPEED))+'children [\n'
    tail=G['tail_home_mm']-h
    bar=((0,(tail+42)/2,16),(12,42-tail,8))
    out+=shape(*bar,grey,name='THROUGH_RACK')
    for t in range(int(tail)+2,42,4):out+=shape((-7,t,16),(3,2.4,8),grey)
    out+=shape((0,39,14),(12,11,18),blue)
    out+=shape((0,39,23),(5,5,4),metal)
    out+=block(389,389)+block(413,414).replace('mass .008','mass '+str(M['pad'])).replace('maxVelocity 3','maxVelocity 0.18')
    head=94+optical
    cz=G['camera_z_mm']-17
    out+=shape((0,(39+head)/2,cz+4),(14,head-39,4),blue)
    out+=shape((0,head,cz+2),(22,24,3),white,name='ME_COLOR')
    # Simulator-only light falloff. This depth channel never reaches mission logic.
    out+='RangeFinder { name "light path" translation 0 '+v(head,cz)+' rotation 0 1 0 1.5707963 width 8 height 8 near .001 minRange .002 maxRange .2 fieldOfView .55 }\n'
    out+=block(419,419).split('] boundingObject')[0].replace('0.092000 .022',v(head,cz))+'] boundingObject Group { children ['
    out+=shape(*bar,None)+shape((0,38,0),(42,28,16),None)+shape((0,head,cz+2),(22,24,3),None)+'] } physics Physics {density -1 mass '+str(M['slider'])+'} } }\n'
    wheels=block(420,467).replace('0.064',v(G['track_mm']/2)).replace('0.032',v(G['radius_mm'])).replace('height 0.016','height '+v(G['tyre_mm'])).replace('maxVelocity 6','maxVelocity '+str(A['wheel_cap'])).replace('mass 0.035','mass '+str(M['wheel']))
    for sign,label in [(1,"LEFT"),(-1,"RIGHT")]:
        holes="".join(shape((r*math.cos(j*math.pi/6),sign*8.83,r*math.sin(j*math.pi/6)),(2.15,.24),grey,"y") for r in (15,22) for j in range(12))
        wheels=wheels.replace("DEF HUB_BOLT_"+label,holes+"DEF HUB_BOLT_"+label)
    out+=wheels
    pieces={'pack':((b,0,71),(61,95,22)),'frame':((58,0,60),(124,102,11)),'electronics':((78,0,91),(74,91,33)),'upper':((0,-13,93),(25,57,25)),'lower':((18,12,33),(25,58,25)),'rack_motor':((x+44,-32,34),(63,25,25))}
    mass=sum(M[k] for k in pieces)
    com=[sum(M[k]*pieces[k][0][i] for k in pieces)/mass for i in range(3)]
    inertia=[]
    for i,j in [(0,0),(1,1),(2,2),(0,1),(0,2),(1,2)]:
        moment=0
        for k,(pos,dims) in pieces.items():
            r=[p-q for p,q in zip(pos,com)]
            moment+=M[k]*(sum(r[l]**2+dims[l]**2/12 for l in range(3) if l!=i) if i==j else -r[i]*r[j])
        inertia.append(moment*1e-6)
    out+=block(468,469)+''.join(shape(pos,dims,None) for pos,dims in pieces.values())+block(472,473)+shape((s,y-10,23),(59,19,28),None)+block(475,478).replace('.13 ','.148 ')
    return out+f"  physics Physics {{ density -1 mass {mass} centerOfMass [ {v(*com)} ] inertiaMatrix [ {' '.join(map(str,inertia))} ] }}\n}}\n"

if __name__=='__main__':
    dest=root/'worlds/current_robot.wbt'
    if '--check' in sys.argv:
        assert dest.read_text()==generate(),'regenerate world'
    else:dest.write_text(generate())
