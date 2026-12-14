"""Read-only, session-specific experimental reduction. Keep raw records outside the app."""
import csv,hashlib,json,re,statistics as st
from pathlib import Path
APP=Path(__file__).resolve().parents[1]
BENCH=APP.parents[1]/'Codes/Test'
def analyse():
    data={}
    index={}
    seen=set()
    controlled=[]
    errors=[]
    for path in sorted([*(BENCH/'tests/results').rglob('*.csv'),*(BENCH/'logs').rglob('*')]):
        if path.suffix not in ('.csv','.log','.json','.jsonl') or not path.is_file():continue
        raw=path.read_bytes()
        sha=hashlib.sha256(raw).hexdigest()
        key=str(path.relative_to(BENCH))
        item=index[key]=dict(sha256=sha,bytes=len(raw),duplicate=sha in seen)
        if sha in seen:continue
        seen.add(sha)
        lines=raw.decode(errors='replace').splitlines()
        if path.suffix=='.csv':
            rows=[r for r in csv.reader(lines) if r and r[0] and not r[0].startswith('#')]
            item.update(rows_including_headers=len(rows),session=[l for l in lines[:3] if l.startswith('#')])
            if path.name=='2026-12-09_line_follow.csv':
                for eye in 'LR':
                    group=[r for r in rows if r[1:3]==['1',eye]]
                    data[eye]=dict(n=len(group),edge_cross_pct=[round(100*sum(int(r[i]) for r in group)/sum(int(r[3]) for r in group),2) for i in [4,7]])
            if path.name=='2026-12-10_cube_scan_lineup.csv':
                residual=[round(float(r[10])*10) for r in rows if r[9]=='DONE']
                data['encoder_residual_mm']=residual
            if path.name=='2026-11-27_ultrasonic.csv':
                data['apparent_mm']={d:10*sum(1 for r in rows if r[1]=='cube' and r[2]==d and 0<float(r[4])<25) for d in ['8','10','12','14']}
            if path.name=='2026-11-30_color_distance.csv':
                data['blue_x1_gap_cm_rgbc']=[(r[1],r[3:7]) for r in rows if r[0]=='blue']
        elif path.suffix=='.log':
            item['header']=lines[:7]
            item['stops']=[l for l in lines if l.startswith('R,')]
            if path.name=='device-monitor-261209-115544.log':
                for i,l in enumerate(lines):
                    if not l.startswith('# drive left 140, right 140') or 'control ON for 700' not in l:continue
                    samples=[]
                    for row in lines[i+1:]:
                        if row.startswith('E,'):
                            f=list(map(int,row.split(',')[1:]))
                            samples.append([f[0],-f[1],-f[2],-f[7],-f[8]])
                        if row.startswith('T,'):
                            controlled.append(dict(ticks=[-int(n) for n in row.split(',')[2:4]],ms_pwm_lr_pps_lr=samples,command=l))
                            break
                data['trim_pct']=[list(map(int,re.findall(r'(\d+) %',l))) for l in lines if 'learned trim left' in l][:len(controlled)]
        else:
            try:
                records=[json.loads(line) for line in lines] if path.suffix=='.jsonl' else [json.loads(raw)]
                item['summary']=[{k:r[k] for k in ('mode','task','time','settings','firmware','outcome','left','right','offset_mm','phase','event') if k in r} for r in records if isinstance(r,dict)]
            except ValueError:errors.append(key)
    # First three runs only. E is the PWM at the sample instant, not an interval mean.
    # Fit a proxy for this load only. Never overwrite the historical open-loop rates.
    rates=[st.median(s[j+3]*136/(s[j+1]-4) for run in controlled[:3] for s in run['ms_pwm_lr_pps_lr'][1:]) for j in range(2)]
    data.update(proxy_at_140=rates,controlled=controlled,inventory=index,partial=errors)
    data['held_out_pps_mae']=[st.mean(abs(s[j+3]-rates[j]*(s[j+1]-4)/136) for run in controlled[3:] for s in run['ms_pwm_lr_pps_lr'][1:]) for j in range(2)]
    return data
if __name__=='__main__':
    d=analyse()
    print({k:v for k,v in d.items() if k not in ('controlled','inventory')})
    (APP/'reports/evidence.json').write_text(json.dumps(d,indent=2))
