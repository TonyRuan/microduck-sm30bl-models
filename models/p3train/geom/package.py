from cadcheck import *
if __name__=='__main__':
 g=Guard(exact=True)
 # Minimum projected radius of all bearing triangles, bounded by their supporting line.
 radial=[]
 for j,k in enumerate(g.joints):
  a=g.axes[j];o=g.anchors[j]
  f=[]
  for name in ['REF_5x3p2x8_sleeve','REF_MR105ZZ']:
   _,_,v,ff=g.raw[g.names.index(k+'/'+name)];vv=v-o
   r=vv-(vv@a)[:,None]*a
   if 'sleeve'in name:
    outer=np.linalg.norm(r,axis=1).max()
   else:
    triangles=r[ff]
    n=triangles.mean(1);n=n/np.linalg.norm(n,axis=1)[:,None]
    inner=np.einsum('kti,ki->kt',triangles,n).min()
  radial.append(inner-outer)
 print('Cylindrical sleeves',np.round(radial,6))
 dump(D/'intervals.json',dict(sig=g.sig,surface_sig=g.surface_sig,radial_mm=radial,intervals=[json.loads((D/f'cert_{j}.json').read_text())for j in range(15)]))
