"""Experimental bare P4 supine controller. Simulation only, no hardware I/O."""
from pathlib import Path
import json
import numpy as np
D=Path(__file__).resolve().parent
class Controller:
    def __init__(self,m):
        self.trajectory=np.array(json.loads((D/'back_params.json').read_text())['targets_rad'])
        self.reference=m.key_ctrl[0].copy()
        self.phase='idle'
    def reset(self,d):
        self.i=0
        self.phase='launch'
    def act(self,d):
        if self.phase=='idle':self.reset(d)
        self.i+=1
        if self.i<=len(self.trajectory):
            self.phase='launch' if self.i<48 else 'swing' if self.i<76 else 'capture'
            return self.trajectory[self.i-1].copy()
        self.phase='hold'
        return self.reference.copy()
