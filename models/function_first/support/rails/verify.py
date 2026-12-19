from pathlib import Path
import sys
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from compare import *
meta=read(HERE/'rail.json')
mods=components(True,True,True)+[dict(key='trunk',body='torso',stl=HERE/'trunk.stl',g=meta['solid_delta_g'],com_mm=meta['com_mm'])]
model=top/'models/all15.xml'
d=Duck(mods,xml=model)
d.names[d.names.index('trunk')]='belly'
results=[]
for n in (5,0,-5,-10,-12,-15,-20,10,15):
    d.pose(n=n)
    hits=d.g.contacts(d.q)
    for row in d.anchors():
        a=d.loads(row)
        scores=balance(d,a,.05,(0.,.15,.3),split=True)['results']
        gaps={k:round(float((a['points_mm'][0]@a['normal'])-max(d.pts(k)@a['normal'])),4) for k in ['BC','A','guard','belly','skin/left_foot','skin/right_foot','skin/lower_bill']}
        print(n,a['contact'],gaps,[round(x['min_peak_nm'],3) if x['min_peak_nm'] is not None else None for x in scores],hits,flush=True)
        results.append(dict(neck_deg=n,contacts=a['contact'],contact_mm=a['points_mm'],clearance_mm=gaps,n=a['normal'],angle_deg=a['body_pitch_deg'],split=scores,pose=a['pose_qpos'],hits=hits))
save(HERE/'support.json',dict(xml_sha256=digest(model),rail_sha256=meta['sha256'],poses=results,axes=d.joints))
