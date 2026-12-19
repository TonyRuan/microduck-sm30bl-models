from pathlib import Path
import sys
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from compare import *
meta=read(HERE/'rail.json')
mods=components(True,True,True)+[dict(key='trunk',body='torso',stl=HERE/'trunk.stl')]
d=Duck(mods,xml=top/'models/all15.xml')
g=d.g
i=g.names.index('trunk')
g.pairs=g.pairs[(g.pairs==i).any(axis=1)]
results={}
for label,ids in [('left_leg',range(5)),('right_leg',range(10,15)),('neck',[5])]:
    hits=[];count=0
    for j in ids:
        lo,hi=np.round(np.degrees(d.m.jnt_range[j+1]),5)
        for a in np.arange(lo,hi+.001,.5):
            q=np.zeros(15);q[j]=np.deg2rad(a)
            r=g.contacts(q);count+=1
            if r:hits.append([d.joints[j],a,r])
    results[label]=dict(samples=count,hits=hits)
    print(label,count,len(hits),hits[:1],flush=True)
hits=[]
for j,q in enumerate(np.load(A/'forward/full.npz')['qpos'][:,7:]):
    r=g.contacts(q)
    if r:hits.append([j,r])
results['walk']=dict(samples=j+1,hits=hits);print('walk',j+1,len(hits),flush=True)
# Separately bound any overlap with the modified gearing in the sagittal plane.
# The rails reside exclusively in [60.98,82] × [-11,11] × [136,160] mm.
rail_lo=np.array([60.98,-11.,136.]);rail_hi=np.array([82.01,11.,160.])
bound={}
for n in np.arange(-55.,17.01,.25):
    d.pose(n=n)
    for k in ['BC','A','D','neck_front','guard','skin/lower_bill','left_arm','right_arm','left_post_A','right_post_A','left_post_B','right_post_B','left_collar','right_collar']:
        v=d.pts(k)
        sep=np.maximum(0.,np.maximum(v.min(0)-rail_hi,rail_lo-v.max(0)))
        gap=np.linalg.norm(sep)
        if k not in bound or gap<bound[k][0]:bound[k]=(float(gap),float(n))
results['axis_box_gap_lower_mm']=bound
print('sweep',bound,flush=True)
save(HERE/'sweep.json',results)
