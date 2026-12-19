from eval6 import *
def describe(z):
 a=np.load(z)
 q=a['qpos'][:,7:]/RAD
 x=q[:,[1,2,3,5,6,11,12,13]].copy()
 print('q bounds',np.round(x.min(axis=0),2),np.round(x.max(axis=0),2))
 print('vmax',np.round(abs(a['vel'][:,6:]).max(0),1))
 for nm in ['knee','neck','hip']:
  if nm=='hip': v=np.maximum(q[:,2],-q[:,12])-86
  if nm=='knee': v=np.maximum(-q[:,3],q[:,13])-86
  if nm=='neck': v=q[:,5]-17
  ids=np.where(v>.0)[0]
  groups=np.split(ids,np.where(np.diff(ids)>1)[0]+1)
  print(nm,[(g[0],g[-1],round(v[g].max(),3))for g in groups if len(g)])
describe('ec12.npz')
