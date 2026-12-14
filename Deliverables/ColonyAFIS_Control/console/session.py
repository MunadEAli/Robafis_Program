"""One isolated job, with normal firmware gates and typed operator prompts."""
import builtins,sys,json,os,secrets
from pathlib import Path
from options import CASES,DRIVE,REAL,SIM
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'bench_compare'),str(root/'verification'),str(root)]
import launcher,usb_mission,megapi

def event(**kw):
    print('@desk '+json.dumps(kw),flush=True)

def ask(prompt):
    key=secrets.token_hex(12)
    event(prompt=prompt,key=key)
    line=sys.stdin.readline()
    if not line:raise KeyboardInterrupt
    msg=json.loads(line)
    if msg['key']!=key:raise ValueError('Expired prompt')
    return msg['value']

def run(job):
    mode,task,s=job['mode'],job['task'],job['options']
    folder=Path(job['dir'])
    if mode=='real':
        if task not in REAL:raise ValueError('Unknown hardware operation')
        builtins.input=ask
        if task=='inspect':
            parse=usb_mission.telemetry
            def snapshot(*args,**kwargs):
                row=parse(*args,**kwargs)
                if not row['armed']:event(snapshot=dict(sensor=row,phase='disarmed'))
                return row
            usb_mission.telemetry=snapshot
        if task in DRIVE:
            save=launcher.save
            def show_result(k,source,r):
                save(k,source,r)
                event(result={key:value for key,value in r.items() if key!='trace'})
            launcher.save=show_result
        if task=='inspect' or task=='jog':
            usb_mission.inspect(jog=task=='jog')
        elif task=='stripe':megapi.check_sensor()
        elif task=='rates':launcher.calibration()
        elif task in ('nominal','empty'):launcher.delivery('delivery-real',task)
        else:launcher.trial(task,'real')
        return
    if mode!='simulation' or task not in SIM:raise ValueError('Unknown task')
    if task=='verify':return launcher.offline_checks()
    if task in ('manual','governor'):
        os.execl(str(root/'Open Simulation.command'),'Open Simulation.command','--'+task)
    os.environ['COLONY_DESK_DIR']=str(folder)
    os.environ['COLONY_DESK_SETTINGS']=json.dumps(s)
    if task in DRIVE:
        rates={k+'_ticks_per_second':s[k] for k in ('left','right')}
        plant={k:s[k] for k in ['power','dead_pwm','start_ms','tau_ms','stop_ms','reversal_ms']}
        result=launcher.simulated(task,s['speed']=='fast',rates,offset=s['offset'],heading=s['heading'],
                    duration=int(s['duration']),surface=s.get('surface','stripe'),plant=plant)
    else:
        import delivery_usb
        os.environ['COLONY_REPORT']=str(folder)
        result=delivery_usb.run([task],visible=s['speed']=='realtime')[0]
        result.setdefault('outcome',result.get('stop') or ('in Habitat' if result.get('placed') else 'placement failed'))
        result['trace_dir']=str(folder)
    if task=='line' and result.get('follow_ms')==0:
        result['outcome']='No line tracking · '+result['outcome']
    result['options']=s
    launcher.save('delivery' if task=='nominal' else task,mode,result)
    event(result={k:v for k,v in result.items() if k not in ('trace','pwm_trim')})

if __name__=='__main__':
    try: run(json.loads(sys.stdin.readline()))
    except KeyboardInterrupt:sys.exit(130)
    except Exception as e:
        msg=str(e)
        lines=[l for l in msg.splitlines() if l.startswith(('ValueError:', 'RuntimeError:', 'Rack not','No cube','Grip not','Turn stalled','Timed out','Water ', 'Lost Water'))]
        event(problem=(lines[-1] if lines else msg or type(e).__name__)[:450])
        raise
