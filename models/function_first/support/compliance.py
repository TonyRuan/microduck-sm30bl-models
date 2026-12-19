"""Local unilateral-spring approximation for a pair of removable thin contact pads.
Small-angle equilibrium, fixed nominal nearest contacts, reactions only vertical.
Each pair of contact points is treated as two springs, with torque via world Jacobians.
"""
from compare import *
import itertools,csv
mods=components(True,True,True)+[dict(key='trunk',body='torso',xyz_mm=tm.load(D/'rails/trunk.stl').vertices)]
s=Duck(mods,xml=top/'models/rocker.xml')
def collect(n):
    s.pose(n=n,h=0)
    row=next(row for row in s.anchors() if abs(row[0][1])<.01)
    rec=s.loads(row)
    R=s.rot;of=s.offset;com=s.com@R.T+of
    points=[];jac=[]
    for name in ['skin/left_foot','skin/right_foot','trunk','guard']:
        vs=s.pts(name); node=s.node[s.names.index(name)]
        for part in ([vs] if name.endswith('foot') else [vs[vs[:,1]>0],vs[vs[:,1]<0]]):
            p=part@R.T+of
            p=p[p[:,2]<=p[:,2].min()+.01].mean(axis=0)
            J=np.zeros((3,s.m.nv));mj.mj_jac(s.m,s.d,J,None,p*.001,int(node+1))
            jac.append(J[2]);points.append(p)
    pts=np.array(points)
    A=np.column_stack([np.ones(6),pts[:,:2]-com[:2]])
    assert np.ptp(pts[2:4,1])>10 and np.ptp(pts[2:4,1])<23
    return A,pts[:,2],np.array(jac),s.bias.copy(),s.ctrl_limits
subsets=[np.array(v)for m in range(6,2,-1)for v in itertools.combinations(range(6),m)]
def response(case,n,data,t,k,kext):
    A,gap,J,bias,limits=data
    gap=gap.copy();gap[2:4]-=t
    if case.endswith('_L'):gap[0]-=.1
    if case.endswith('_L3'):gap[0]-=.3
    if case.endswith('_R3'):gap[1]-=.3
    if case.endswith('_R'):gap[1]-=.1
    K=np.array([kext,kext,k,k,kext,kext])
    for ix in subsets:
        B=A[ix];M=B.T*K[ix]
        try:u=np.linalg.solve(M@B,M@gap[ix]+[s.weight,0,0])
        except np.linalg.LinAlgError:continue
        F=K*np.maximum(A@u-gap,0)
        if max(abs(F@A-[s.weight,0,0]))>1e-6:continue
        tq=bias-F@J
        assert max(abs(tq[:6]))<1e-6
        motor=tq[6:]*.980665/limits
        left,right=F.reshape(3,2).T
        split=np.abs(left-right)/np.maximum(.1,left+right)
        return dict(case=case,n=n,rail_per_side_N_per_mm=k,end_per_side_N_per_mm=kext,added_mm=t,feet_N=F[:2].sum(),trunk_N=F[2:4].sum(),guard_N=F[4:].sum(),rail_compression_mm=F[2:4].max()/k,peak_Nm=max(abs(motor)),neck_Nm=motor[5],tilt_deg=np.degrees(np.linalg.norm(u[1:])),peak_axis=s.joints[np.argmax(abs(motor))],max_unbalance=max(split))
    raise ValueError(n)
out=[];cases=[('rigid',0,400,100),('hard_pad',3,400,100),('soft_pad',3,12,100),('softer_ends',3,12,25),('firm_pad',3,24,100),('soft_limit',3,8,100)]
cases+= [('equal12',3,12,12),('equal15',3,12,15),('equal8',3,12,8)]
for key,t,k,ext in cases.copy():
    for side in ['L','R','L3','R3']:cases.append((key+'_'+side,t,k,ext))
for n in np.round(np.linspace(-10,-16,601),2):
    data=collect(n)
    for case,t,k,kext in cases:out.append(response(case,n,data,t,k,kext))
with (top/'tests/compliance.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=out[0].keys());w.writeheader();w.writerows(out)
items=[]
for case,*_ in cases:
    subset=[a for a in out if a['case']==case]
    mid=[a for a in subset if min(a['feet_N'],a['trunk_N'])>=1]
    x=dict(case=case,shared_band_deg=[mid[0]['n'],mid[-1]['n']] if mid else None,shared_width_deg=round(len(mid)*.01,2),max_rail_compression_mm=max(a['rail_compression_mm']for a in subset),peak_Nm=max(a['peak_Nm']for a in subset),max_tilt_deg=max(a['tilt_deg']for a in subset),pad_step_N=max(abs(a['guard_N']-b['guard_N']) for a,b in zip(subset,subset[1:])),max_unbalance=max(a['max_unbalance']for a in subset))
    print(x);items.append(x)
save(top/'tests/compliance.json',items)
