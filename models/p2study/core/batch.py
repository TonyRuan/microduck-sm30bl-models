from build import *
sys.path.insert(0,str(S))
import replay as v
import contextlib,multiprocessing as mp
def trial(w):
 case,pro,tc,seconds,ratio,lag,mu,grams,jitter,seed,trace=w
 v.D=S
 path=str((O/case).resolve())if case not in ['balance','ready']else case
 pf=str((D/pro).resolve())if pro!='tuned'else pro
 v.O=D/'traces';v.O.mkdir(exist_ok=True)
 with contextlib.redirect_stdout(open(os.devnull,'w')):
  x=v.run((path,pf,ratio,lag,mu,grams,jitter,tc),trace,seconds,seed)
 x['case']=case;x['profile']=pro
 return x
def show(x):print(x['case'],x['profile'],x['tc'],x['ratio'],x['lag'],round(x['sec'],2),x['stop'],x['alternations'],*[round(x[p],3)for p in ['dx','dy','sat','rms','p99','lift','ss','fs','fmax']],*[round(x['ak'][p],3) for p in ['rms','p99','sat']],round(x['kn']['p99'],3),flush=True)
def batch(inputs,fn,n=6):
 res=[]
 with mp.Pool(n)as pool:
  for x in pool.imap(trial,inputs):
   show(x);res.append(x);save(D/(fn+'.json'),res)
if __name__=='__main__':
 opts=[(k,'tuned',tc,20,1.,0,.75,0.,0.,8765,False)for tc in (2,4.33)for k in sys.argv[2:]]
 batch(opts,sys.argv[1])
