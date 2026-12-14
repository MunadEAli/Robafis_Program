"""Simulation-only plant. Never write these values into a commissioned board profile."""
import json, math, random
from pathlib import Path
C=json.loads(Path(__file__).with_suffix('.json').read_text())
G,A,R=C['geometry'],C['axis'],C['route']
TPR=[A['shaft_ticks']*k/math.tau for k in A['external']]
RACK_SPEED=A['stroke_mm']*.001*A['pps100']/A['ticks']

class Motor:
    def __init__(self,side,rate,**changes):
        self.p=C['plant']|changes
        self.gain=rate/(140-self.p['dead_pwm'])/TPR[side]
        self.last=self.wait=self.speed=0

    def step(self,pwm,ms):
        p=self.p
        if pwm and self.last*pwm<=0:
            self.wait=p['reversal_ms'] if self.last else p['start_ms']
        self.last=pwm
        demand=math.copysign(max(0,min(abs(pwm),255)-p['dead_pwm']),pwm)*self.gain*p['power']
        cap=A['wheel_cap']
        demand=max(-cap,min(cap,demand))
        tau=p['tau_ms'] if pwm else p['stop_ms']
        delay=min(ms,self.wait)
        self.wait-=delay
        self.speed=self.speed*math.exp(-ms/tau)+demand*(1-math.exp(-(ms-delay)/tau))
        return self.speed

class Eyes:
    def __init__(self):
        self.state=[False,False]
        self.next=0
        self.queue=[]
        self.output=None

    def read(self,t,reflectance,height=15,contrast=1):
        p=C['eyes']
        if t>=self.next:
            self.next=t+p['period_ms']
            for i,sign in enumerate((1,-1)):
                y=G['eye_y_mm']+sign*G['spacing_mm']/2
                spot=p['spot_mm']*height/G['eye_z_mm']
                dark=sum(reflectance(G['eye_x_mm'],y+j*spot/20) for j in range(-10,11))/21
                self.state[i]=dark*contrast >= p['leave' if self.state[i] else 'enter']
            if self.output is None: self.output=self.state.copy()
            self.queue.append((t+p['latency_ms'],self.state.copy()))
        while self.queue and t>=self.queue[0][0]: self.output=self.queue.pop(0)[1]
        return self.output

class Beam:
    """Webots has already rejected grazing rays. Add sampling and fringe error only."""
    def __init__(self):
        self.p=C['echo']
        self.rng=random.Random(self.p['seed'])
        self.next=self.value=self.nearest=0

    def read(self,t,d):
        if t>=self.next:
            self.next=t+self.p['period_ms']
            if not 30<=d<=self.p['max_mm']:
                self.value=self.nearest=0
            elif self.rng.random()<self.p['drop']: self.value=0
            else:
                edge=not self.nearest or d>self.nearest+4
                self.nearest=min(self.nearest or d,d)
                self.value=round(d+(self.rng.uniform(8,self.p['edge_mm']) if edge else self.rng.uniform(-1,1)))
        return self.value
