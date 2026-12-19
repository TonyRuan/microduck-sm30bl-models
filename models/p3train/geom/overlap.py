from cadcheck import *
import trimesh as tm,manifold3d as md
def main():
 g=Guard()
 tests=[(0,'trunk','left_hip_roll/rear_plugs',-22.,-14.),(2,'left_roll_pitch','left_hip_pitch/REF_SM30BL_case',64.5,66.2),(2,'left_roll_pitch','left_hip_pitch/REF_SM30BL_case',84.75,86.),(3,'left_thigh','left_shin',41.,48.),(9,'head_L','lower_bill',-1.,.2)]
 result=[]
 for j,i,k,lo,hi in tests:
  p=[]
  for name in [i,k]:
   _,node,v,f=g.raw[g.names.index(name)]
   m=tm.Trimesh(v,f)
   w=md.Manifold(md.Mesh64(np.array(m.vertices,dtype=float),np.array(m.faces,dtype=np.uint64)))
   assert w.status()==md.Error.NoError,(name,w.status())
   p.append(w)
  assert g.node[g.names.index(i)]==g.parents[j]and g.node[g.names.index(k)]==j+1
  v=[];a=g.axes[j];o=g.anchors[j]
  for x in np.arange(lo,hi+.001,.05):
   R=Rotation.from_rotvec(a*np.deg2rad(x)).as_matrix();u=p[1].transform(np.column_stack((R,o-R@o)))
   shared=(p[0]^u);v.append([x,max(0,shared.volume())])
  peak=max(v,key=lambda u:u[1]);print(j,i,k,peak,flush=True)
  result.append(dict(joint=g.joints[j],pair=[i,k],max_mm3=peak[1],at_deg=peak[0],samples_deg_mm3=v))
 dump(D/'overlap.json',result)
if __name__=='__main__':main()
