from falls import *
def modify(m,pad=.0005,tc=.003,stop=None):
 ids=[i for i,(j,k) in enumerate(zip(m.pair_geom1,m.pair_geom2))if any(m.geom(x).name.startswith('local_mouth_REF_SM30BL_horn')for x in [j,k])]
 m.pair_margin[ids]=pad;m.pair_solref[ids,0]=tc
 if stop:m.jnt_solref[1:,0]=stop
 return ids
if __name__=='__main__':
 p=D/'trial';p.mkdir(exist_ok=True)
 for pad,tc,stop in [(.2,.003,None),(.3,.003,None),(.4,.003,None),(.5,.003,None),(.5,.003,.003),(.7,.003,.003),(.5,.006,None)]:
  m=model();ids=modify(m,pad*.001,tc,stop);print('inputs',len(ids),pad,tc,stop)
  for case in ['fl','fr']:
   d=start(m,case);q=[];interfered=[]
   for i in range(900):
    mj.mj_step(m,d);q.append(d.qpos.copy())
    for c in d.contact:
     if min(c.geom)>0:interfered.append((i,1000*c.dist))
   c=np.rad2deg(np.array(q)[:,7:]);print(case,'over',max(np.maximum(np.rad2deg(m.jnt_range[1:,0])-c,c-np.rad2deg(m.jnt_range[1:,1])).max(0)),'soft',len(interfered),min((x[1]for x in interfered),default=0))
   np.savez(p/f'{case}_{pad}_{tc}_{stop}.npz',qpos=np.array(q))
