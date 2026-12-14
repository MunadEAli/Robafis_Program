"""One catalogue for controls and server-side validation."""
import math
DRIVE=['straight','line','direct','balanced']
CASES=['nominal','empty','stationary','photo','shifted','near','far','rotated','wrong-colour','slip','box','robot','short-close']
SIM=DRIVE+CASES+['manual','governor','verify']
REAL=['straight','line','direct','nominal','empty','inspect','stripe','jog','rates']
def field(title,default,limits,group,scope='trial',unit=''):
    return dict(title=title,default=default,limits=limits,group=group,scope=scope,unit=unit)

def settings(profile,model):
    p=model['plant']
    d={
    'duration':field('Run time',700,[100,20000,5],'Starting pose','drive','ms'),
    'offset':field('Side offset',0,[-50,50,1],'Starting pose','drive','mm'),
    'heading':field('Heading',0,[-30,30,1],'Starting pose','drive','°'),
    'linePreset':field('Steering preset',1,[1,3,1],'Starting pose','line'),
    'surface':field('Marking','stripe',['stripe','break','junction','wide','gap','black'],'Starting pose','line'),
    'pwm':field('Direct PWM',140,[10,220,1],'Direct power','direct'),
    'spot_mm':field('Spot width',model['eyes']['spot_mm'],[1,8,.1],'Line sensor','line','mm'),
    'latency_ms':field('Readout latency',model['eyes']['latency_ms'],[0,100,5],'Line sensor','line','ms'),
    'period_ms':field('Sample interval',model['eyes']['period_ms'],[5,100,5],'Line sensor','line','ms'),
    'contrast':field('Contrast',1,[.1,1,.05],'Line sensor','line','×'),
    'speed':field('Playback','realtime',['realtime','fast'],'Webots'),
    'left':field('Left at PWM 140',profile['left_ticks_per_second'],[1,950,.1],'Motor response','trial','ticks/s'),
    'right':field('Right at PWM 140',profile['right_ticks_per_second'],[1,950,.1],'Motor response','trial','ticks/s'),
    'power':field('Power factor',p['power'],[.5,1.2,.01],'Motor response','trial','×')}
    for k,title,lo,hi in [('dead_pwm','Deadband',0,40),('start_ms','Startup delay',0,200),('tau_ms','Response time',1,300),('stop_ms','Coasting time',1,300),('reversal_ms','Reversal delay',0,200)]:
        d[k]=field(title,p[k],[lo,hi,1],'Motor response','trial','PWM' if k=='dead_pwm' else 'ms')
    for k,label,states,scope in [
        ('motorL','Left drive · 1',['normal','half power','off'],'trial'),
        ('motorR','Right drive · 2',['normal','half power','off'],'trial'),
        ('eyes','Line eyes · P5',['normal','white','black','swapped'],'line'),
        ('sonar','Ultrasonic · P6',['normal','no echo'],'mission'),
        ('colour','Colour · P7',['normal','invalid'],'mission'),
        ('gyro','Gyro · P8',['normal','missing','frozen'],'mission'),
        ('rack','Rack · 3',['normal','stalled'],'mission'),
        ('jaw','Jaws · 4B',['normal','no closure'],'mission')]:
        d[k]=field(label,'normal',states,'Module states',scope)
    return d

def check(schema,values):
    if set(values)!=set(schema):raise ValueError("Settings changed. Reload the console.")
    for k,f in schema.items():
        val=values[k]; bounds=f['limits']
        if isinstance(bounds[0],str):
            if val in bounds:continue
        elif type(val) in (int,float) and math.isfinite(val) and bounds[0]<=val<=bounds[1]:
            if abs(val/bounds[2]-round(val/bounds[2]))<1e-6:continue
        raise ValueError(f"Check {f['title']} • {bounds}")
    return values

def applicable(task,f):
    return task in DRIVE+CASES and f['scope'] in ['trial','drive' if task in DRIVE else 'mission',task]


def authorize(mode,task,confirmation,problem):
    if task not in {'real':REAL,'simulation':SIM}[mode]:
        raise ValueError('Unsupported mode')
    if mode=='real':
        if task!='rates' and confirmation!='USB':
            raise ValueError('Real hardware requires explicit USB confirmation.')
        if task in ('nominal','empty') and problem:
            raise ValueError('Delivery locked. Check '+problem)
