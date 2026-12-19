from stages import *
def enter(a):
 m,p,d=setupjob(a);k=a['case'];z,s,q=step(m,p,d,bank[k][:routes[k]['rise_start']])
 return m,p,d
def inspect(a):
 m,p,d=enter(a);z,x,q=step(m,p,d,part(a['case'],'rise'));g=gravity(x)
 t=metrics(m,d)
 return dict(a={k:a.get(k,0)for k in ['ratio','mu','lag','case','tag']},ok=bool(t[0]<.08 and abs(t[1]-.203)<.01 and t[2]<.06 and t[3]<.45),g=g,states=x,other=max(z[:,3]),peak=z[:,:3].max(),head=max(np.convolve(z[:,6],np.full(5,.2),'valid')))
if __name__=='__main__':
 jobs=[dict(case=c,tag=c)for c in ('ff','prone')]+[a for a in dev()if a['case']in ('ff','prone')]
 with Pool(3)as pool:a=pool.map(inspect,jobs)
 save(root/'rises.json',a)
 for y in a:print(y['a']['tag'],y['ok'],round(y['other'],2),round(y['peak'],2),np.round(np.array(y['g'])[20:103:10,0],2))
