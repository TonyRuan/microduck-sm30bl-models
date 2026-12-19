from pathlib import Path
import sys, json, numpy as np,csv
D=Path(__file__).resolve().parent;K=D.parent/'MicroDuck_SM30BL_P4'
sys.path.insert(0,str(K/'geom'))
from cadcheck import Guard,fcl,make,dump
import xml.etree.ElementTree as ET
path=(D.parents[1]/'fit_42/assembly/paths.json')
ports=json.loads(path.read_text())[:38]
def transform(r,q):
    if r['seq'] in (30,31):
        s=-1 if r['seq']==30 else 1
        return np.eye(3),np.array([-q*.4,s*np.interp(q,[0,5,10,120],[0,3.5,5,60]),np.interp(q,[0,5,10,120],[0,2.5,7.5,90])])
    if not r.get('tilt',False):return np.eye(3),q*np.array(r['d'])/np.linalg.norm(r['d'])
    side=1 if r['seq']==18 else -1
    ang=np.radians(side*min(q*2.5,11))
    a,b=np.cos(ang),np.sin(ang);rot=np.array([[1,0,0],[0,a,-b],[0,b,a]])
    ctr=np.array([4.86,18*side,175.])
    return rot,ctr-rot@ctr+np.array([0.,.12*side*min(q,4.4),-q])
def trial(g,r):
 i=r['seq'];q=np.zeros((1,15));q[0,9]=np.deg2rad(r.get('mouth_deg',0.))
 R,t=g.fk(q)
 # Art only; no extras or hardware. Step 11 only attaches screws.
 ar={n:(v@R[0,j].T+t[0,j],f)for n,j,v,f in g.raw[:nart]}
 A=[n for n in ar if n.split('/')[0]in r['moving']]
 B=[n for n in ar if n.split('/')[0]in r['fixed']]
 assert not(set(A)&set(B))and A and B
 def bbox(group):
  v=np.array([[ar[n][0].min(0),ar[n][0].max(0)]for n in group])
  return (v.sum(axis=1)/2,(v[:,1]-v[:,0])/2)
 an,ah=bbox(A);bn,bh=bbox(B)
 ob={};hits={}
 def o(n):
  if n not in ob:ob[n]=make(*ar[n])
  return ob[n]
 end=max(120.,float(r['end_mm']))
 s=float(.10)
 vals=np.arange(s,end+.0001,s)
 transforms=[transform(r,v)for v in vals]
 M=np.array([u[0] for u in transforms]);tt=np.array([u[1] for u in transforms])
 for ai,a in enumerate(A):
  p=M@an[ai]+tt;h=abs(M)@ah[ai]
  ok=(np.abs(p[:,None,:]-bn[None,:,:])<=h[:,None,:]+bh[None,:,:]).all(axis=-1)
  if not np.any(ok):continue
  for frame,bid in zip(*np.where(ok)):
   b=B[bid]
   x=o(a);y=o(b)
   x.setTransform(fcl.Transform(M[frame],tt[frame]))
   if fcl.collide(x,y,fcl.CollisionRequest(),fcl.CollisionResult()):hits.setdefault(a+' + '+b,[]).append(round(float(vals[frame]),3))
  o(a).setTransform(fcl.Transform())
 print(r['step'],len(A),len(B),len(vals),'hits',[(k,min(v),max(v),len(v))for k,v in hits.items()][:4],flush=True)
 return [str(r['step']),len(A),len(B),end,s,len(vals),sum(len(v)for v in hits.values())],hits
if __name__=='__main__':
 g=Guard(K/'simulation/balance.xml');nart=len(ET.parse(K/'simulation/balance.xml').findall('.//body/geom[@class="art"]'))
 print('art',nart,g.names[nart-1:nart+2],flush=True)
 assert nart==145
 rows=[];logs={}
 for r in ports:
  if r['seq']==11:continue
  row,log=trial(g,r);logs[row[0]]=log;rows.append(row)
 dump(D/'hits.json',logs)
 with (D/'assembly.csv').open('w',encoding='utf-8-sig',newline='')as f:
  w=csv.writer(f);w.writerow(['步骤','移动可视实体数','固定可视实体数','参数 q 上限 mm','取样间隔 mm','采样次数（不含最终贴合点）','可视三角面相交的零件对累计次数']);w.writerows(rows)
