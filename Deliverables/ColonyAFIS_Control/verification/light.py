"""Stationary optical sensitivity, illustrative RGB and leakage fractions only."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from colony.optics import Optical
eye=Optical()
for rgb in [(20,92,199),(245,245,245),(220,10,5)]:
    for gap in (10,15,20,40):
        for leak in ([0,.25,1,4] if rgb[0]==245 else [0]):
            eye.p['blue_leak']=leak
            for i in range(6):eye.sample(eye.next,rgb,gap=gap)
            print(rgb,gap,leak,eye.raw,eye.label())
eye.sample(eye.next,(0,0,0),valid=False)
assert eye.label()=='Unknown'
