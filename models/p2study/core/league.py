from refine import *
def play(w):
 trial,p,n,lag,ratio=w
 prepare(trial)
 x=read(BASE/(p+'.json'))['parameters']
 z=ex.quick(dict(lag=lag,ctrl=dict(enumerate(x)),secs=n,ratio=ratio));z.pop('param')
 return dict(name=p,**z,l=lag,r=ratio,trial=trial)
def run(names,scenes,fn,n=20):
 args=[(tag,p,n,a,b)for p in names for tag,a,b in scenes]
 rows=[]
 with mp.Pool(6,initializer=start2) as pool:
  for t in pool.imap(play,args):
   print(t['name'],t['trial'],t['l'],t['r'],*[round(t[x],3)for x in ['sec','err','dx','dy','sat','rms','p99','yaw']],flush=True);rows.append(t)
   (BASE/(fn+'.json')).write_text(json.dumps(rows,default=lambda a:a.tolist()))
if __name__=='__main__':
 run(sys.argv[2:],[('b10',a,b)for a,b in [(0,1.),(5,1.),(10,1.),(0,.85),(5,.9)]],sys.argv[1])
