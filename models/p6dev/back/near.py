from cadlean import *
g=Guard()
r.init()
for n,j,v,f in g.raw:
 if n in ['rear_tray','right_ankle/rear_plugs','right_ankle/REF_SM30BL_case','electronics','left_ankle/rear_plugs','head_pitch_yaw','head_roll/F03_drive_cheek']:
  print(n,j,np.round([v.min(0),v.max(0)],2),len(v))
print(g.origin,g.anchors)
q=[]
for u in r.path(np.load('k0.npy')):
 r.fast(r.m,r.d,u,r.buf);q.append(r.d.qpos.copy())
R,T=g.fk(q)
for i in [11,12,13,14,31,32,33,34,35,36]:
 for side,j in [('left',5)] if i>20 else [('right',15)]:
  k=g.names.index(side+'_ankle/rear_plugs');v=g.raw[k][2]@R[i,j].T+T[i,j]
  print(i,np.round([v.min(0),v.max(0)],2))
