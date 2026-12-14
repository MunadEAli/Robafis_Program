"""Camera to simulated BH1745 pairs. Only the production classifier decides colour."""
import ctypes, tempfile, subprocess, math
from pathlib import Path
from .prototype import C,G

class Optical:
    def __init__(self):
        root=Path(__file__).resolve().parents[1]
        headers=root/'core'
        if not headers.exists():headers=root.parents[1]/'Codes/Test/src/core'
        with tempfile.TemporaryDirectory() as td:
            lib=Path(td)/'mix.dylib'
            subprocess.run(['clang++','-std=c++17','-dynamiclib','-O2','-I',str(headers),'-x','c++','-','-o',str(lib)],input='''
#include "color_id.h"
extern "C" int mix(float* d,float* bg){
    return int(colorid::classifyMix(colorid::Params{},d,bg).colour);
}
''',text=True,check=True)
            self.mix=ctypes.CDLL(str(lib)).mix
        self.p=C['light']
        self.bg=self.p['background']
        self.seq=self.next=0
        self.skip=True
        self.on=None
        self.raw=[0]*4
        self.valid=self.kind=0

    def sample(self,t,rgb,valid=True,gap=G["camera_z_mm"]-30):
        if t<self.next:return
        self.next=t+self.p['integration_ms']
        if not valid:
            self.valid=self.kind=0
            self.on=None
            self.skip=True
            return
        # Chroma-weighted basis from x1 desk test at 10 mm. Unknown optical throughput.
        r,g,b=rgb
        weights=[max(0,min(r,g)-b),max(0,b-r),max(0,r-g)]
        coverage=min(1,sum(weights)/90)*min(1,(15/max(1,gap))**2)
        refs=[[2880,3998,497,406],[279,865,1065,97],[2313,508,222,178]]
        light=[sum(w*q[i] for w,q in zip(weights,refs))/max(1,sum(weights)) for i in range(4)]
        ambient=[260,390,220,40]
        if self.on is None:
            f=coverage*self.p['gain']*.68*min(1,(10/max(gap,1))**2)
            self.on=[round(u+(1-.85*coverage)*v+f*z+self.p['blue_leak']*blue) for u,v,z,blue in zip(ambient,self.bg,light,refs[1])]
            return
        self.raw=[max(0,a-b) for a,b in zip(self.on,ambient)]
        self.valid=2 if max(self.on)>=65535 else 1
        self.on=None
        if self.skip:
            self.skip=False
            self.valid=0
            return
        self.seq+=1
        vector=ctypes.c_float*4
        self.kind=self.mix(vector(*self.raw),vector(*self.bg)) if self.valid==1 else 0

    def label(self):
        if self.valid!=1:return "Unknown"
        if self.kind:return "Water" if self.kind==2 else "Other"
        if self.raw[3] and math.dist([n/self.raw[3] for n in self.raw[:3]],[n/self.bg[3] for n in self.bg[:3]])<=1:return "Empty"
        return "Unknown"
