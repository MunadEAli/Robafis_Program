"""Non-nominal outcome report, never conflate expected failure with delivery."""
import os,json
from pathlib import Path
import delivery_usb
out=Path(__file__).resolve().parents[1]/"reports/challenge"
out.mkdir(exist_ok=True,parents=True)
os.environ["COLONY_REPORT"]=str(out)
results=[]
for case in ("photo","rotated","near","far","box","robot","slip","short-close"):
    try: result=delivery_usb.run([case])[0]
    except Exception as e:result=dict(case=case,error=str(e))
    results.append(result)
    (out/"results.json").write_text(json.dumps(results,indent=2))
    print(case,result.get("placed"),result.get("stop"),flush=True)
