"""Rigid assembly path resampling. XYZ coordinates in the complete robot's zero pose (mm).
Each transform takes the receiving group AWAY from the other group. Invert time to assemble.
Preinstalled port screws are in place. Current/future port hardware is omitted.
"""
from pathlib import Path
import sys, json, argparse, hashlib
import numpy as np
import fcl, trimesh, manifold3d as md
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve().parent;R=HERE.parent;ROOT=R.parent
sys.path.insert(0,str(R/'print/audit'))
from penetration import BooleanStation
from open_heads import solid, pin, as_mesh
from bolt_access import read, component,ports
from join import label
REF=ROOT/'review_42/print/audit'
order=read(REF/'order.json')
original={row['seq']:row for row in read(REF/'routes.json')}
portspec={(a,p['joint']):p for a,p in ports()}
def unit(v):return np.asarray(v,dtype=float)/np.linalg.norm(v)
def about(axis,point,angle):
    rr=Rotation.from_rotvec(unit(axis)*np.radians(angle)).as_matrix()
    return rr,np.asarray(point)-rr@point
def path(row,s):
    if row.get('tilt',False):
        side=1 if row['seq']==18 else -1
        r,t=about([1,0,0],[4.86,side*18.,175.],side*min(s*2.5,11))
        return r,t+np.array([0.,.12*side*min(4.4,s),-s])
    if row.get('trajectory'):
        key=np.array(row['trajectory'])
        ts=np.array([np.interp(s,key[:,0],q) for q in key[:,1:].T])
        r,t=about(row['axis'],row['pivot'],ts[3])
        return r,t+ts[:3]
    return np.eye(3),s*unit(row['d'])
def prepare():
    paths={x['seq']:dict(d=original[x['seq']]['route']) for x in order if x['seq']!=11}
    for seq in (16,25):paths[seq]['d']=original[seq]['direction']
    for seq in (18,27):paths[seq]=dict(tilt=True)
    for seq in (19,28):paths[seq]=dict(d=[1,0,2])
    for seq in (20,29):paths[seq]=dict(d=[0,0,-1])
    paths[30]=dict(d=[-.75,-1,1.0])
    paths[31]=dict(d=[-.75,1,1.2])
    for f in sorted((R/'paths').glob('*/solution.json')):
        for k,v in read(f).items():paths[int(k)]=v
    return paths
def plan():
    steps=prepare()
    sequence=read(HERE/'sequence.json') if (HERE/'sequence.json').exists() else list(range(1,37))
    assert sorted(sequence)==list(range(1,37))
    groups={v:{v} for x in order for v in (x['joint'],x['receiver'])}
    out=[]
    for seq in sequence:
        row=order[seq-1].copy()
        a,b=groups[row['receiver']],groups[row['joint']]
        row.update(moving=sorted(a),fixed=sorted(b))
        if a==b:row['lock_only']=True
        else:row.update(steps.get(seq,{}))
        for k in a|b:groups[k]=a|b
        out.append(row)
    return out
def matrix(r,t):return np.c_[r,t].tolist()
class Bench(BooleanStation):
    def __init__(self):
        super().__init__()
        self.hand={}
        self.special={}
        for r in order:
            tag={'fixed+':'fixed_positive','fixed-':'fixed_negative','moving':'moving'}[r['port']]
            name=r['joint']+'/'+tag+'_port_heads'
            i=self.names.index(name)
            self.hand[i]=r['seq']
            spec=portspec[r['receiver'],r['joint']]
            # Include the seated full 8 mm shank as well as the head in the approach audit.
            screws=[pin(1.5,np.array(h),np.array(spec['normal']),-4.5,3.5) for h in spec['holes']]
            body=md.Manifold.batch_boolean([self.body(i),*screws],md.OpType.Add)
            self.replace(i,body)
        self.ready=set()
    def replace(self,i,body):
        self.cache[i]=body
        m=as_mesh(body)
        self.solids[i]=component(m.vertices,m.faces)
        self.low[i],self.high[i]=m.bounds
    def open_bill(self,angle):
        j=read(R/'training/cad_guard/geometry.json')['joints']['mouth']
        for i,c in enumerate(self.parts):
            if c['motion']=='mouth':
                if i not in self.special:self.special[i]=self.body(i)
                self.replace(i,self.special[i].transform(matrix(*about(j['axis'],j['center'],angle))))
    def members(self,tags):
        return np.asarray([i for i,n in enumerate(self.names) if label(n) in tags and (i not in self.hand or self.hand[i] in self.ready)],int)
    def pairs(self,A,B,r,t):
        mid=(self.high[A]+self.low[A])*.5@r.T+t; ext=(self.high[A]-self.low[A])*.5@np.abs(r.T)
        lo=mid-ext;hi=mid+ext
        ab=np.where(np.all(np.minimum(hi[:,None,:],self.high[B])-np.maximum(lo[:,None,:],self.low[B])>1.e-5,axis=2))
        return A[ab[0]],B[ab[1]]
    def probe(self,A,B,r,t):
        a,b=self.pairs(A,B,r,t)
        if not len(a):return
        xf=fcl.Transform(r,t)
        for i in np.unique(a):self.solids[i].setTransform(xf)
        req=fcl.CollisionRequest(num_max_contacts=1,enable_contact=False)
        for i,j in zip(a,b):
            if fcl.collide(self.solids[i],self.solids[j],req,fcl.CollisionResult()):
                inter=self.body(i).transform(matrix(r,t))^self.body(j)
                v=inter.volume()
                if v>1.e-8:yield i,j,v,list(inter.bounding_box())
        for i in np.unique(a):self.solids[i].setTransform(fcl.Transform())
    def test(self,row,h):
        A=self.members(row['moving']);B=self.members(row['fixed'])
        assert len(A) and len(B) and not set(A)&set(B)
        reach=0.
        if row.get('trajectory'):reach=row['trajectory'][-1][0]
        else:
            # End at full AABB separation from every obstacle.
            while reach<800:
                r,t=path(row,reach)
                if (row.get('tilt') and reach<10) or reach==0:reach+=1;continue
                mid=(self.high[A]+self.low[A])*.5@r.T+t
                ext=(self.high[A]-self.low[A])*.5@np.abs(r.T)
                if np.any((mid-ext).min(0)>self.high[B].max(0)+1) or np.any((mid+ext).max(0)<self.low[B].min(0)-1):break
                reach+=1.
        assert reach<800
        ss=np.unique(np.round(np.r_[0.,np.arange(.025,min(reach,5.),min(h,.05)),np.arange(0.,reach,h),reach],7))
        hits={};peak=0.
        for x in ss:
            r,t=path(row,x)
            for i,j,v,b in self.probe(A,B,r,t):
                tag=self.names[i]+' / '+self.names[j]
                peak=max(v,peak)
                if v>hits.get(tag,{}).get('mm3',0):hits[tag]=dict(mm3=v,q=x,box=b)
            if peak>.05 and x>=5 and h>.1:break
        assert not len(self.pairs(A,B,*path(row,reach))[0])
        return dict(seq=row['seq'],pairs=len(A)*len(B),moving_components=len(A),fixed_components=len(B),
                    already_installed_bolts=sum(i in self.hand for i in np.r_[A,B])*4,
                    end_mm=reach,step_mm=h,poses=len(ss),peak_mm3=peak,collisions=hits)
if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('numbers',nargs='*',type=int);cli.add_argument('--step',type=float,default=.10)
    cli.add_argument('--tag',default='trial')
    opt=cli.parse_args()
    st=Bench();records=[];angle=0.
    steps=plan()
    for row in steps:
        seq=row['seq']
        if (not opt.numbers or seq in opt.numbers) and not row.get('lock_only'):
            if row.get('d') is None and not row.get('tilt') and not row.get('trajectory'):
                print('Pending',seq,flush=True)
            else:
                if row.get('mouth_deg',0.)!=angle:angle=row.get('mouth_deg',0.);st.open_bill(angle)
                result=st.test(row,opt.step)
                print(seq,'range',result['end_mm'],'samples',result['poses'],'max mm3',round(result['peak_mm3'],6),list(result['collisions'])[:4],flush=True)
                records.append(result)
        st.ready.add(seq)
    (HERE/(opt.tag+'.json')).write_text(json.dumps(records,indent=2)+'\n')
