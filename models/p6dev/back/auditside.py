from side import *
if __name__=='__main__':
 sys.path.append('/tmp/microduck-cad-env/lib/python3.12/site-packages')
 from cadcheck import Guard
 g=Guard(P6/'simulation/balance.xml')
 for s in sys.argv[1:]:
  name=s+('_path' if s=='fr' else '_best');y=np.load(name+'.npy')
  prefix0,_,_=prefix(s);p=np.vstack((prefix0,y))
  z,a=run(p,case=s,wait=0.0) if False else run(p[1:],case=s,wait=.02)
  if not np.array_equal(p[0],a['ctrl'][0]):
   m=load();d=setup(m,s);q=[];stops=[];velo=[]
   for u in p:
    for j in range(20):
     if j==0:d.ctrl[:]=u
     limit(m,d);mj.mj_step(m,d);q.append(d.qpos.copy());stops.append(abs(d.efc_force[d.efc_type==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)]).max(initial=0));velo.append(abs(d.qvel[6:]).max())
   a['qpos']=np.array(q);a['stop']=np.array(stops);a['vel']=np.array(velo)[:,None].repeat(21,1)
  q=a['qpos'];h=len(prefix0)*20
  print(s,h,np.round(fwd(q[-1,3:7]),5),a['stop'][h:].max(),abs(a['vel'][h:,6:]).max(),flush=True)
  y=g.audit(q[2000::2]);save(s+'_cad.json',y)
  print(s,'CAD',y['clashes'],{k:[min(v)*2+2000-h,max(v)*2+2000-h]for k,v in y['hits'].items()},flush=True)
