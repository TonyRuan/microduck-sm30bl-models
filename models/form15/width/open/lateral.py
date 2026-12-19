from finalpath import *
def sweep(obs,h,n):
    # Search shaft and head at the same axial height, translate into the selected hole.
    def hit(m):
        o=collision_obj(m)
        return [k for k,g in obs if fcl.collide(o,g,fcl.CollisionRequest(),fcl.CollisionResult())]
    def hull(start,end,r,v):
        p=trimesh(pin(h,n,start,end,r)).vertices
        return tm.convex.convex_hull(np.vstack((p,p+v)))
    for dep in [.4,.25,1.,2.,4.]:
        if hit(trimesh(pin(h,n,5.17,13.15+dep,2.85))):continue
        for inc in [0,.2,.5,1,2]:
            for ang in [0,90,-90,180]+[k for k in range(10,360,10)if k%90]:
                u=np.array([inc,np.sin(np.deg2rad(ang)),np.cos(np.deg2rad(ang))])
                v=u/np.linalg.norm(u)*120
                if hit(hull(11.5+dep,13.15+dep,2.85,v)):continue
                if hit(hull(3.5+dep,11.5+dep,1.50,v)):continue
                return dict(standoff_mm=dep,outward_unit=v/120,span_mm=120)
def run():
 root=D/'d4_x0'
 r=load(D/'path.json')
 for side,idx in [('left',14),('right',23)]:
  n=np.array([1.,0,0])
  shift=[0,-4 if side=='left'else 4,0]
  k=group(side,'knee',[0,0,0]);s=[(side+'_shin',tm.load(root/(side+'_shin.stl')))]
  a=group(side,'ankle',shift)+[(name,loadpart(name).apply_translation(shift)) for name in names if name.startswith(side+'_ankle/fixed_')and '_port_' in name]
  t=[(side+'_thigh',loadpart(side+'_thigh'))]
  holes=np.array(next(z['ports'][1]['holes'] for z in load(C/'outputs/thigh/parts.json') if z['name']==side+'_thigh'))
  m=t+s+k+a;obs=[(z,collision_obj(g)) for z,g in m]
  body=trial(t,s+k+a,n,.04)
  body['shin_only']=trial(t,s,n,.04)
  access=probe(m,holes,n)
  entries={i:sweep(obs,holes[i-1],n) for i in [3,4]}
  v=dict(route=body,tool=access,lateral=entries,moving=[z for z,g in t],fixed=[z for z,g in s+k+a])
  print(idx,body,access,entries,flush=True)
  r[str(idx)]=v
 dump(D/'path.json',r)
if __name__=='__main__':run()
