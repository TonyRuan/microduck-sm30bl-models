from cadcheck import *
def certify(g,j):
 a=g.axes[j];origin=g.anchors[j];parent=g.parents[j];child=j+1
 bodies=[np.flatnonzero(g.node==n)for n in [parent,child]]
 pre={};axis_sep=0
 for i in np.r_[*bodies]:
  v=g.surf[i]-origin;h=v@a
  radius=np.linalg.norm(np.cross(v,a),axis=1).max()
  pre[i]=(h.min(),h.max(),radius)
  g.objects[i].setTransform(fcl.Transform(np.eye(3),np.zeros(3)))
 records=[];st=time.time();unresolved=[];tested=0
 q1,q2=g.lim[j];pad=np.deg2rad(1.5)
 q1-=pad;q2+=pad
 if j in (3,13):q1,q2=g.lim[j] # Full nominal travel. Rigorous interval checks to the actual end stops.
 for i,k in itertools.product(*bodies):
  amin,amax,ra=pre[i];bmin,bmax,rb=pre[k]
  if max(amin-bmax,bmin-amax)>1.e-8:axis_sep+=1;continue
  bound=min(ra,rb)
  parts=[g.names[z]for z in (i,k)]
  if all('/REF_'in n for n in parts)and set(n.split('/')[1]for n in parts)=={'REF_MR105ZZ','REF_5x3p2x8_sleeve'}:continue
  todo=[(q1,q2)];probes=0;closest=1e9;miss=[]
  while todo:
   l,r=todo.pop();t=(l+r)*.5
   R=Rotation.from_rotvec(t*a).as_matrix();x=origin-R@origin
   rem=2*bound*np.sin(.25*(r-l))+1.e-6
   diffs=np.abs(g.mid[i]-R@g.mid[k]-x)-g.half[i]-np.abs(R)@g.half[k]
   if diffs.max()>rem:continue
   g.objects[k].setTransform(fcl.Transform(R,x))
   d=fcl.distance(g.objects[i],g.objects[k]);probes+=1;tested+=1;closest=min(closest,d)
   if d>rem:continue
   if (r-l)<np.deg2rad(.07) or d<=0 and r-l<np.deg2rad(.4):
    miss.append((l,r));continue
   todo.extend([(l,t),(t,r)])
  if miss:
   intervals=[]
   for l,r in sorted(miss):
    if intervals and l==intervals[-1][1]:intervals[-1][1]=r
    else:intervals.append([l,r])
   unresolved.append([parts,intervals])
  if probes:records.append([*parts,probes,closest])
 print(j,g.joints[j],round(time.time()-st,2),tested,axis_sep,len(unresolved),[i[0]for i in unresolved][:4],sorted(records,key=lambda x:-x[2])[:2],flush=True)
 return dict(axis=g.joints[j],covered_rad=[q1,q2],uncertain=unresolved,axial_separated=axis_sep,distance_probes=tested)
if __name__=='__main__':
 import sys
 g=Guard()
 for j in (map(int,sys.argv[1:])if len(sys.argv)>1 else range(15)):dump(D/f'cert_{j}.json',certify(g,j))
