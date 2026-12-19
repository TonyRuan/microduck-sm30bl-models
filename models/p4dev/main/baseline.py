from trial import *
P3=H.parents[1]/'p3dev/MicroDuck_SM30BL_P3'
def batch(arg):
 ix,n,begin=arg
 m=mj.MjModel.from_xml_path(str(P3/'simulation/balance.xml'))if ix=='P3'else load('balance')
 cfg=dict(stand=[-12.7,-27.9,-36.9,-6.6,-.3],parameters=read(D/'tuned.json')['parameters'])
 if ix=='P4':cfg=read(D/'balance.gait.json')
 q,pre=pose(m,cfg['stand'])
 trim=m.actuator_gainprm[:,0]*pre
 a=run(m,cfg,n,1,0,413,None,1,begin);a.update(config=ix,static_gravity_hold_Nm=trim.tolist())
 return a
if __name__=='__main__':
 with Pool(4)as pool:
  out=list(pool.imap(batch,[(ix,n,b)for ix in ['P3','P4-unretuned','P4']for n,b in [(20,True),(60,False)]]))
 for x in out:print(x['config'],x['n'],x['mass_g'],round(x['duration'],3),round(x['sat_pct'],5),round(x['dx'],3),round(x['p99'],4),round(x['peak'],4),np.round(x['static_gravity_hold_Nm'][:5],3))
 save(OUT/'comparison.json',out)
