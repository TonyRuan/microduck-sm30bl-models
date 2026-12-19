from base import *
from balance import pose_duck,evaluate
import itertools
from check15 import cad
from scipy.optimize import linprog
def stress(s,case):
    R,offset=s.rot,s.offset;C=s.com@R.T+offset;cloud=[];jac=[]
    for name in ('skin/left_foot','skin/right_foot','guard'):
        pts=s.pts(name)
        for v in ([pts]if name!='guard'else [pts[pts[:,1]>0],pts[pts[:,1]<0]]):
            P=v@R.T+offset
            pt=P[P[:,2]<=P[:,2].min()+.01].mean(0)
            cloud.append(pt)
            J=np.zeros((3,s.m.nv));mj.mj_jac(s.m,s.d,J,None,pt*.001,int(1+s.node[s.names.index(name)]))
            jac.append(J[2])
    pts=np.asarray(cloud);A=np.column_stack([np.ones(4),pts[:,:2]-C[:2]])
    assert np.all(np.abs(pts[:,2])<.08)
    w=np.array([s.weight,0,0]);zs=[]
    for k,err in itertools.product([12,50,100],[-.3,-.1,0.,.1,.3]):
        z=pts[:,2].copy();z[0]-=err
        for mask in np.eye(5,4).tolist()[::-1]:
            K=k*(1.-np.array(mask))
            try:u=np.linalg.solve(A.T@(A*K[:,None]),w+A.T@(z*K))
            except np.linalg.LinAlgError:continue
            f=k*np.maximum(0,A@u-z)
            if max(abs(f@A-w))>1e-6:continue
            req=s.bias-f@jac
            assert max(abs(req[:6]))<1e-7
            torque=abs(req[6:])
            zs.append(dict(stiffness=k,left_foot_error=err,forces_N=f,peak=float(max(torque)),neck=torque[5],axis=s.joints[np.argmax(torque)],disp_mm=max(f/k),tilt_change_deg=np.degrees(np.linalg.norm(u[1:]))))
            break
    assert len(zs)==15
    return zs
def run():
    tag='simple'
    s=pose_duck(tag)
    g=cad(tag);results=[]
    for n in np.linspace(-4,-20,65):
        h=min(10,n+16);leg=(-30,10,4)
        a=evaluate(s,n,h,leg)
        assert a['torque'] is not None and set(a['contacts'])=={'foot','guard'}
        s.pose(k=leg,n=n,h=h)
        r=next(row for row in s.anchors() if np.linalg.norm(row[0]-(-mj_quat_to_R(a['pose'][3:7])[2]))<1e-6)
        rec=s.loads(r)
        a['hits']=g.contacts(a['pose'][7:]);a['elastic']=stress(s,a);results.append(a)
    save(D/'data/simple_tip.json',results)
    print('poses',len(results),'hits',sum(bool(a['hits'])for a in results),'ideal',min(a['torque']for a in results),max(a['torque']for a in results),'lower',min(a['lower']for a in results),'shell',min(a['shell']for a in results))
    for k in [12,50,100]:
        for e in (0,.1,.3):
            z=[v for a in results for v in a['elastic']if v['stiffness']==k and abs(v['left_foot_error'])==e]
            print(k,e,round(max(v['peak']for v in z),3),max(z,key=lambda v:v['peak'])['axis'],round(max(v['forces_N'][2:].max()for v in z),2))
def mj_quat_to_R(q):
 v=np.empty(9);mj.mju_quat2Mat(v,q);return v.reshape(3,3)
if __name__=='__main__':run()
