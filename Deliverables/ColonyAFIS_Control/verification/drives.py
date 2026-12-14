"""Small deterministic Webots variation matrix. Store full command traces separately."""
import sys,json
from pathlib import Path
from evidence import APP,analyse
sys.path.insert(0,str(APP/'bench_compare'))
import launcher
out=APP/'reports/drives'
out.mkdir(parents=True,exist_ok=True)
rates=analyse()['proxy_at_140']
slow=dict(zip(('left_ticks_per_second','right_ticks_per_second'),rates))
cases=[('raw','direct',{}),('closed','straight',{}),('a4','line',{}),
       ('proxy','straight',dict(profile=slow)),('proxy-line','line',dict(profile=slow)),
       ('low','straight',dict(plant={'power':.85})),('high','straight',dict(plant={'power':1.10}))]
for k,offset,heading,surface in [('edge',0,0,'stripe'),('plus',4,4,'stripe'),('minus',-4,-4,'stripe'),('crooked',6,-8,'stripe'),('loss',0,0,'break'),('junction',0,0,'junction'),('wide',0,0,'wide')]:
    cases.append((k,'line',dict(duration=3200,offset=offset,heading=heading,surface=surface)))
cases.extend([("balanced","balanced",{}),("balanced-proxy","balanced",dict(profile=slow)),
              ("balanced-low","balanced",dict(plant={"power":.85})),
              ("balanced-high","balanced",dict(plant={"power":1.10}))])
for k,task,settings in cases:
    if "--candidate" in sys.argv and task!="balanced":continue
    r=launcher.simulated(task,True,**settings)
    (out/(k+'.json')).write_text(json.dumps(r))
    print(k,r['left'],r['right'],r['offset_mm'],r['edge_pct'],r['crossed_pct'],round(r['stop_mm'],1),r['outcome'],flush=True)
