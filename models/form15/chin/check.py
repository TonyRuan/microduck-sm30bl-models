from shape import *
from scipy.spatial import ConvexHull
def test():
 out={}; q=tr.load_mesh(D/'cad/contact_only.stl'); ss=solid(q)
 L=mesh('lower_bill');m=solid(L)
 gap=[(float(a),ss.min_gap(m.transform(motion(a)[:3]),10))for a in np.arange(0.,30.01,.5)]
 out['mouth_gap_mm']=dict(gap)
 print('mouth',min(gap,key=lambda v:v[1]),flush=True)
 out['head_gap_mm']={k:ss.min_gap(solid(mesh(k)),15)for k in head if k not in ('head_L','head_R','lower_bill')}
 def points(k):
  v=k.vertices
  return v[ConvexHull(v).vertices]
 top=np.vstack([points(mesh(k))for k in ['head_L','head_R','face']]); jaw=points(L);toe=points(q)
 t=np.arange(40.,100.1,.25);a=np.radians(t);n=np.column_stack([np.sin(a),a*0,-np.cos(a)])
 margin=lambda v:(toe@n.T).max(0)-(v@n.T).max(0)
 H=margin(top); J=margin(jaw)
 out['pitch_head_bill_mm']=list(zip(t,H,J))
 print('sample',out['pitch_head_bill_mm'][::20])
 for delta in (0,2,3):
  values=t[np.minimum(H,J)>=delta]
  print(delta,values.min(),values.max())
 (D/'stats/clearance.json').write_text(json.dumps(out,indent=2))
if __name__=='__main__':test()
