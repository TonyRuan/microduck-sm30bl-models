from extract import *
from scipy.spatial.transform import Rotation
def challenge(side,mesh,dx):
    p=prepare(mesh,dx,side);xyz=p['nodes'];eyes=[]
    # Left rear contact from P6D range/right5, mirrored to R only as virtual test.
    pos=np.array([-62.41897583,48.15159225,224.62054443])
    axis=np.array([.43444290,-.78997520,-.43266447])
    f=np.zeros((len(xyz),3,3));q=np.linalg.norm(xyz-pos,axis=1)<5.5
    for i,v in enumerate((axis,[0,-1,0],[0,0,-1])):f[q,:,i]=np.array(v)/q.sum()
    p['f']=np.column_stack([p['f'],f.reshape(-1,3)])
    fe=FE(p);c,e=fe.response(np.ones(len(p['cells'])))
    return dict(load_counts=p['load_counts']+[int(q.sum())],cases=p['cases']+['corner_right5','corner_normal_y','corner_vertical'],compliance=c.tolist(),voxels=len(p['cells']),omitted=p['omitted'])
def run(side):
    m=original(side)
    t=layout(side)[1]
    d=tm.load(P/'P6D_FDM/print'/f'body_{side}.stl').apply_transform(t)
    z=tm.load(D/'t50'/f'body_{side}.stl').apply_transform(t)
    rep={}
    for dx in (1.,.8):
        data={k:challenge(side,v,dx)for k,v in [('base',m),('P6D',d),('SIMP',z)]}
        for k,v in data.items():
            assert v['load_counts']==data['base']['load_counts']
            ratio=np.array(data['base']['compliance'])/v['compliance']
            print(side,dx,k,'relative',ratio.round(4),'volume',v['voxels'],'omitted',v['omitted'],flush=True)
            v['relative_stiffness']=ratio.tolist()
        rep[dx]=data
    (D/f'check_{side}.json').write_text(json.dumps(rep,indent=1))
if __name__=='__main__':
 for s in 'LR':run(s)
