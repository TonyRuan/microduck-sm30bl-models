from prepare import *
import sys,numpy as np
S=H/'P6/simulation'
sys.path.insert(0,str(S));from rebuild import preload
for k in ('seat','balance'):preload(S/(k+'.xml'))
