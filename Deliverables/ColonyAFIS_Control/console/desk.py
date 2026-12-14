"""Private JSON pipes for the local Mac window. No network listener."""
import sys,json,hashlib,os,signal,subprocess,threading,time,secrets,tempfile,shutil,fcntl
from pathlib import Path
from datetime import datetime
from options import authorize,settings,check,applicable,CASES,REAL,SIM
APP=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(APP/'bench_compare'),str(APP)]
import launcher,usb_mission
P=usb_mission.PROFILE
LOGS=launcher.BENCH/'logs'
STORE=APP/'reports/console'
PREF=STORE/'simulation.json'
schema=settings(launcher.load_profile(),json.loads((APP/'colony/prototype.json').read_text()))
defaults={k:v['default'] for k,v in schema.items()}
guard=threading.RLock()
output=threading.Lock()
active=None
files={}
def emit(**data):
    with output: print(json.dumps(data,allow_nan=False),flush=True)
def stamp():
    return datetime.now().astimezone().strftime('%Y%m%d-%H%M%S-%f')
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.exists() else ''
def atomic(p,data):
    p.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.NamedTemporaryFile('w',dir=p.parent,delete=False) as t:
        json.dump(data,t,indent=2,allow_nan=False);t.write('\n')
    os.replace(t.name,p)
def issue(p):
    if p.get('simulation_only'):return 'Simulation profile rejected'
    try:usb_mission.validated(p)
    except ValueError as exc:return str(exc).split(': ')[-1]
    return '' if p.get('route_and_retention_verified') is True else 'route_and_retention_verified'
def config():
    p=json.loads(P.read_text())
    try:
        pref=check(schema,defaults|(json.loads(PREF.read_text()) if PREF.exists() else {}))
    except (ValueError,TypeError):
        pref=defaults
        emit(error="Saved defaults are incompatible. Using project settings until you save again.")
    emit(config=dict(schema=schema,sim=check(schema,defaults|pref),profile=p,missing=issue(p),
        revision=digest(P),preset=digest(PREF),real=REAL,simulation=SIM,drives=launcher.NAMES,cases=CASES))
def save_profile(msg):
    if msg['revision']!=digest(P):raise ValueError('Profile changed on disk. Reload before editing.')
    p=json.loads(P.read_text())
    if p.get('simulation_only'):raise ValueError('This file is simulation-only.')
    incoming=msg['values']
    allowed=set(p)|{'jaw_forward_mm','route_and_retention_verified','left_ticks_per_rev','right_ticks_per_rev','wheel_dead_pwm'}
    if set(incoming)-allowed:raise ValueError('Unexpected calibration field')
    new=p|incoming
    for k in ('left_ticks_per_rev','right_ticks_per_rev','wheel_dead_pwm'):
        if new.get(k) is None:new.pop(k,None)
    if new!=p:
        if msg.get('confirm')!='SAVE':raise ValueError('Enter SAVE to update physical calibration.')
        # Incomplete records remain locked. Validate each supplied field using existing limits.
        trial={k:v for k,v in new.items() if v is not None}
        invalid=issue(trial).split(', ')
        bad=[k for k in invalid if k.split()[0] in trial and trial[k.split()[0]] is not False] if invalid!=[''] else []
        if bad:raise ValueError('Check '+', '.join(bad))
        if new.get('route_and_retention_verified') and issue(new):raise ValueError('Complete the profile before approving the route.')
        dest=STORE/'backups'/(stamp()+'-delivery.json')
        dest.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(P,dest)
        if digest(P)!=msg['revision']:raise ValueError('Concurrent edit. Reload before saving.')
        atomic(P,new)
    config()
    emit(notice='Physical profile saved. No firmware changed.')
def history():
    global files
    paths=list(launcher.RESULTS.glob('*.json'))+list((LOGS/'delivery').glob('*.jsonl'))+list((launcher.RESULTS/'failed').glob('*.json'))
    entries=[];files={}
    for p in sorted(paths,key=lambda p:p.stat().st_mtime_ns,reverse=True)[:150]:
        try:
            if p.suffix=='.jsonl':
                rows=[json.loads(l) for l in p.read_text().splitlines() if l.strip()]
                d=dict(task='delivery',mode='real',outcome=rows[-1].get('event','incomplete'),reason=rows[-1].get('reason'))
            else:d=json.loads(p.read_text())
            if not isinstance(d,dict):continue
            item={k:d[k] for k in ('time','task','mode','ms','left','right','offset_mm','edge_pct','crossed_pct','outcome','finish_s','reason','settings','options','cube_xy_mm','stop_mm','travel_mm','error') if k in d}
            if p.parent.name=='failed':item.update(mode='real',outcome='incomplete')
            ident=digest(p)
            files[ident]=p
            entries.append(dict(item,id=ident,name=p.name))
        except (OSError,ValueError,IndexError,AttributeError):continue
    emit(history=entries)
def frames(path):
    if path.suffix=='.jsonl':
        return [r for l in path.read_text().splitlines() if (r:=json.loads(l)).get('sensor')]
    d=json.loads(path.read_text())
    if d.get('trace_dir'):
        folder=Path(d['trace_dir']).resolve()
        if folder.is_relative_to(launcher.RESULTS.resolve()) or folder.is_relative_to(STORE.resolve()):
            for p in folder.glob('*.jsonl'):return frames(p)
    return [dict(ms=r[0],left=r[1],right=r[2],eyes=r[3:5],offset_mm=r[5]) for r in d.get('trace',[]) if isinstance(r,list) and len(r)>=6]

class Session:
    def __init__(self,msg):
        self.mode=msg['mode'];self.task=msg['task']
        self.real=self.mode=='real'
        authorize(self.mode,self.task,msg.get('confirm'),issue(json.loads(P.read_text())) if self.real else '')
        ops={} if self.real else {k:v for k,v in check(schema,msg['values']).items() if applicable(self.task,schema[k])}
        self.dir=STORE/'sessions'/stamp()
        self.dir.mkdir(parents=True)
        self.lock=(STORE/'session.lock').open('a')
        try:fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise ValueError('Another console session is active.')
        self.key=None;self.stopped=False;self.problem=None
        self.live=self.dir/(self.task+'.jsonl' if self.task in CASES else 'live.jsonl')
        job=dict(task=self.task,mode=self.mode,options=ops,dir=str(self.dir))
        atomic(self.dir/'request.json',job)
        self.process=subprocess.Popen([sys.executable,'-B','-u','console/session.py'],cwd=APP,text=True,
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,start_new_session=True)
        self.send(job)
    def send(self,data):
        self.process.stdin.write(json.dumps(data)+'\n');self.process.stdin.flush()
    def stop(self):
        if self.stopped:return
        self.stopped=True
        if self.process.poll() is None:
            if self.real:self.process.send_signal(signal.SIGINT)
            else:
                os.killpg(self.process.pid,signal.SIGINT)
                threading.Thread(target=self.end_sim,daemon=True).start()
    def end_sim(self):
        time.sleep(2)
        try:os.killpg(self.process.pid,signal.SIGTERM)
        except ProcessLookupError:pass
    def tail(self):
        pos=0
        while True:
            time.sleep(.12)
            if self.process.poll() is not None and not self.live.exists():return
            if not self.live.exists():continue
            try:
                with self.live.open('rb') as f:
                    f.seek(pos); lines=f.readlines()
                    for l in lines:
                        if not l.endswith(b'\n'):break
                        pos+=len(l)
                        d=json.loads(l)
                        if 'sensor' in d or 'ms' in d:emit(frame=d)
            except (OSError,ValueError):pass
            if self.process.poll() is not None:return
    def monitor(self):
        global active
        watch=threading.Thread(target=self.tail,daemon=True);watch.start()
        with (self.dir/'output.log').open('w') as log:
            for line in self.process.stdout:
                log.write(line)
                if line.startswith('@desk '):
                    data=json.loads(line[6:])
                    if 'key' in data:self.key=data['key']
                    if 'problem' in data:self.problem=data['problem']
                    emit(**data)
                elif line.startswith('Mission record: ') and self.real:
                    path=Path(line.partition(': ')[2].strip())
                    if path.parent==LOGS/'delivery':self.live=path
                elif line.strip() and 'GLD_TEXTURE' not in line:emit(line=line.strip()[:600])
        rc=self.process.wait();watch.join(1)
        with guard:
            self.lock.close()
            active=None
            emit(running=False,done='Stopped' if self.stopped else 'Failed' if rc else 'Finished',code=rc)
            history()

def dispatch(m):
    global active
    cmd=m['cmd']
    if cmd=='stop':
        if active:active.stop()
        return
    if cmd=='answer':
        if active and active.key and active.key==m['key'] and not active.stopped:
            active.key=None;active.send(m)
        return
    if active and cmd!='show':raise ValueError('Finish or stop the current session first.')
    if cmd=='init':config();history()
    elif cmd=='history':history()
    elif cmd=='replay':
        if m['id']=='example':
            emit(replay=frames(APP/'reports/drives/closed.json'))
        else:emit(replay=frames(files[m['id']]))
    elif cmd=='show':
        path=files[m['id']] if 'id' in m else {'logs':STORE,'guide':APP/'Commissioning.md','checklist':APP/'Robot-Test-Checklist.md','reports':APP/'reports','folder':APP}[m['target']]
        if path==STORE:STORE.mkdir(parents=True,exist_ok=True)
        args=['-R'] if 'id' in m else ['-a','TextEdit'] if path.suffix=='.md' else []
        subprocess.Popen(['/usr/bin/open']+args+[str(path)])
    elif cmd=='profile':save_profile(m)
    elif cmd=='preset':
        if digest(PREF)!=m['preset']:raise ValueError('Preset changed on disk. Reload first.')
        atomic(PREF,check(schema,m['values']));config();emit(notice='Simulation defaults saved on this Mac.')
    elif cmd=='start':
        active=Session(m);emit(running=True)
        threading.Thread(target=active.monitor,daemon=True).start()
    else:raise ValueError('Unknown action')
if __name__=='__main__':
    try:
        for line in sys.stdin:
            with guard:
                try:dispatch(json.loads(line))
                except Exception as e:emit(error=str(e),running=bool(active))
    finally:
        if active:
            active.stop()
            try:active.process.wait(4)
            except subprocess.TimeoutExpired:pass
