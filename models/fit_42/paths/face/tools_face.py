from pathlib import Path
import sys
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'head'))
from tools_head import *
HOME=Path(__file__).resolve().parent
from bolt_access import OUT
from sweep import baseline
facings=['skin/face','skin/eye_ring','skin/camera_blank','skin/lamp_blank']
def centers():
    layout=read(OUT/'frame/placement.json')
    shift=np.array(layout['official_trunk_shift_before_scaling'])
    return [(np.array([81.25,side*31,z])+shift)*layout['scale'] for side in (1,-1) for z in (124.5,139.)]
