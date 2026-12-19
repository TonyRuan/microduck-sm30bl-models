from replay import *
sys.path.insert(0,str(D.parent))
from geom.floor import model
def check(p):
 side=p.split('_')[2]
 m=model(head_guard=True);d=setup(m,side);run(m,d,d.ctrl,2)
 start=(d.qpos.copy(),d.qvel.copy(),d.ctrl.copy(),d.qacc_warmstart.copy())
 trials=[read(p)]
 if Path(p+'.peak').exists():trials+=[json.loads(row)for row in Path(p+'.peak').read_text().splitlines()]
 print('trials',len(trials),flush=True)
 cache={}
 best=1.e6
 for j,a in enumerate(trials):
  u=[np.array(row[:15]) for row in a['x'] for _ in range(round(row[-1]*50))]+[m.key_ctrl[0].copy()]*86;key=b''
  d.qpos[:],d.qvel[:],d.ctrl[:],d.qacc_warmstart[:]=start
  out=[]
  for i,g in enumerate(u):
   key+=g.tobytes()
   if key in cache:
    d.qpos[:],d.qvel[:],d.ctrl[:],d.qacc_warmstart[:]=cache[key]
   else:
    run(m,d,d.ctrl+np.clip(g-d.ctrl,-340*DEG*.02,340*DEG*.02),.02)
    if i<len(u)-82:cache[key]=(d.qpos.copy(),d.qvel.copy(),d.ctrl.copy(),d.qacc_warmstart.copy())
   out.append(d.qpos.copy())
   if i>len(u)-85 and d.qpos[2]<.124:break
  err=np.linalg.norm(rot(d.qpos[3:7])-rot(m.key_qpos[0,3:7]))+np.linalg.norm(d.qvel[:6])*.15+3*abs(d.qpos[2]-.203)
  if err<best:
   best=err;q=np.array(out);print(j,round(err,4),round(q[:,9].max()/DEG,1),*describe(m,d),flush=True)
   save('recover_'+side+'.json',dict(x=a['x'],source=side,rate=340,mouth=3,error=err))
   np.savez('recover_'+side+'.npz',qpos=q)
  if best<.001:break
if __name__=='__main__':check(sys.argv[1])
