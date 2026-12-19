from pathlib import Path
import sys
here=Path(__file__).resolve().parent
H=next(p for p in here.parents if (p/'P6'/'probe'/'seat.py').exists())
sys.path[:0]=[str(H/'train'),str(H)]
from engine import *
from base import U
from brace import Brace
tags=['back0','right1','prone0','fl3','fr1']
def load(tag):
 j=read(here/'prelude.json')[tag]
 with np.load(here/'prelude.npz')as src:u=src[tag]
 m,p,d=setupjob(j)
 step(m,p,d,u)
 b=Brace()
 b.bias=u[-1,4]-U['rise'][89,4]
 return m,p,d,b
