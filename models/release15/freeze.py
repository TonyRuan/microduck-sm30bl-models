from common import *
import trimesh as tm,numpy as np
choices={'head_L':3,'head_R':2,'body_L':3,'body_R':3,'left_yaw_roll':1,'right_yaw_roll':1}
if __name__=='__main__':
 stats={}
 for k,i in choices.items():
  p=D/'tmp'/f'choice{i}';prior=tm.load(source(k));stats[k]=read(p/(k+'.json'))
  path=E/'slicing'/(k+'.json')
  prior_slice=read(path)
  if prior_slice['sha256']==sha(source(k)):write(D/'tmp'/(k+'_original.json'),prior_slice)
  copy(p/(k+'.stl'),out(k));copy(p/(k+'_test.json'),path)
  v=tm.load(out(k));assert v.is_volume and v.body_count==1
  a=prior.apply_transform(stats[k])
  np.testing.assert_allclose(v.triangles,a.triangles,atol=.00005)
 write(E/'reorient.json',stats)
 for k in ['trunk','col_trunk']:copy(D/'hip/cad'/(k+'.stl'),D/'cad'/(k+'.stl'))
 copy(D/'hip/trunk.json',E/'trunk.json')
 for k in list(num)+gauge:
  print(k,profile(k),read(E/'slicing'/(k+'.json'))['sha256']==sha(out(k)),flush=True)
