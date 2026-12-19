"""Run the project's 1 kHz limit/torque and contact checks for every chosen 50 Hz controller."""
import argparse, hashlib
from fast import D,S,P2,mp,os,v,read,save
profiles = {
 'mild': [(-5,1.)],
 'random': [(-10,1.)],
 'nominal': [(0,1.)],
 'fixed': [(0,1.),(5,1.),(10,1.),(0,.85),(5,.9)],
 'stress': [(0,1.),(5,1.),(10,1.),(0,.85),(5,.9),(-5,1.),(-10,1.),(-5,.9)],
 'jitter': [(-5,1.),(-10,1.),(-5,.9)],
 'reduced': [(0,.85),(0,.80),(0,.75),(5,.9)],
}
def digest(path):
 return hashlib.sha256(path.read_bytes()).hexdigest()
def check(job):
 out,p,n,lag,ratio,mu,w,j,seed,trace=job
 file=D/out/(f'{p}_{n}s_{lag}_{ratio}_{mu}_{w}_{j}_{seed}.json')
 model=os.getenv('XML','balance')
 v.O=D/out
 path=D/(p+'.json')
 cfg=read(path)
 assert cfg['parameters'][0]==cfg['period_s'] and cfg['period_s']==.32
 run=v.run((model,str(path.with_suffix('')),ratio,lag,mu,w,j,2),trace and lag==0 and ratio==1.,n,seed)
 run['profile']=p
 run['sha256']=dict(parameters=digest(path),model=digest(S/(model+'.xml')),controller=digest(S/'feedback.py'),verify=digest(S/'verify.py'),bounds=digest(S/'bounds.json'))
 save(file,run)
 return run
def main():
 parser=argparse.ArgumentParser()
 parser.add_argument('parameters',nargs='+')
 parser.add_argument('--out',default='validation')
 parser.add_argument('--set',default='fixed',choices=profiles.keys())
 parser.add_argument('--seconds',default=60,type=int)
 parser.add_argument('--trace',action='store_true')
 parser.add_argument('--seeds',nargs='+',type=int,default=[None])
 args=parser.parse_args()
 (D/args.out).mkdir(exist_ok=True)
 jobs=[(args.out,p,args.seconds,l,r,.75,0,0,seed,args.trace) for l,r in profiles[args.set]for p in args.parameters for seed in (args.seeds if l<0 else [None])]
 with mp.Pool(3)as pool:
  results=pool.map(check,jobs,chunksize=1)
 save(D/args.out/'report.json',results)
if __name__=='__main__':main()
