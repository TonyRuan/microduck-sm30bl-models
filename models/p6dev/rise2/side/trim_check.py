from traced import *
def detailed(i):
 a=jobs[i];k=a['case'];key=a.get('g',235)
 if key not in models:models[key]=apparatus(a)
 m=models[key];m.geom_friction[m.geom_contype>0,0]=a.get('mu',.75)
 d=setup(m,k,a.get('pitch',0),a.get('roll',0))
 u=np.ascontiguousarray(np.load('trim.npz')[k],float)
 q=np.empty((len(u)*20,22));x=np.zeros(9);y=np.zeros(9)
 for v,w,o in [(u[:100],q[:2000],x),(u[100:],q[2000:],y)]:
  sim(m._address,d._address,len(v),v.ctypes.data,float(a.get('ratio',1)),int(a.get('lag',0)),o.ctypes.data,w.ctypes.data)
 np.savez(H/'qlogs'/f'trim_{i:02d}_{k}.npz',qpos=q)
 t=np.r_[fwd(d.qpos[3:7]),d.qpos[2],np.linalg.norm(d.qvel),y,x]
 print(i,np.round(t[[0,2,4,5,6,13,14,15,19]],3),flush=True)
 return t
if __name__=='__main__':
 with open('trim.csv','w',encoding='utf-8-sig')as out:
  w=csv.writer(out);w.writerow(list(rows[0]))
  for i,a in enumerate(jobs):
   if a['case']=='fr':w.writerow(['trim',i,'fr']+list(detailed(i)))
   else:
    z=next(r for r in rows if r['variant']=='new'and int(r['index'])==i);z['variant']='trim';w.writerow(list(z.values()))
