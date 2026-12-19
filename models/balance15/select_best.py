from scan import mp,np,D,S,sys,json,mj
import scan as s, top
def params(v,steps=1000):
 return tuple(v[k]for k in 't h a n p off'.split())+(json.loads(v['ctrl']),steps)
def start(base):
 s.init(file=S/'simple.xml' if base=='simple' else D.parent/'form15/scene'/(base+'.xml'))
def test(tup):
 v,idx,off=tup;u=params(v);r=s.quick((*u[:5],u[5]+off,*u[6:]))
 r.update(idx=idx)
 return r
def select(file,base='simple',offset=0,num=40):
 vs=top.load(file)
 shortlist=[i for i,v in enumerate(vs)if v['sec']>=5 and v['dx']>=.074*(v['sec']-1.02) and abs(v['dy'])<.068 and v['hgt']>5.1 and v['sat']<4 and v['vmax']<6.6]
 ids=sorted(shortlist,key=lambda i:vs[i]['loss']+.25*max(0,6-vs[i]['hgt'])+.8*abs(vs[i]['dy'])+.18*abs(vs[i]['dx']-.084*(vs[i]['sec']-1.1)))[:int(num)//2]
 ids+=sorted((i for i in shortlist if i not in ids),key=lambda i:vs[i]['loss'])[:int(num)-len(ids)]
 print(len(ids),flush=True)
 with mp.Pool(8,initializer=start,initargs=(base,)) as w:
  y=list(w.imap(test,[(vs[i],i,float(offset))for i in ids]))
 if not y:return
 s.write('full_'+file+'_'+base+str(int(offset)),y)
 top.show(sorted(y,key=lambda v:v['rms']+.01*v['sat']+.15*max(0,1.61-v['dx'])+abs(v['dy'])*.2+.2*max(0,20-v['sec'])),5)
if __name__=='__main__':select(*sys.argv[1:])
