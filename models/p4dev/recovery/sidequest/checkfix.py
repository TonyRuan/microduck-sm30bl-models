from beam import *
import validate_recovery as v
def scorearg(arg):
 h,rate,stop,c=arg
 cfg=json.load(open('opts.json'))
 if isinstance(h,list):
  new=[[.02*i,*a]for i,*a in h]
 else:new=[[stop,rate,-35,-24,20,-45,h]]
 cfg['back']['fold']=new
 class Adj(Controller):
  def __init__(self,m):super().__init__(m,gains=cfg)
 v.Controller=Adj
 r=v.run('back',xml=base,sec=8,savepath=ROOT/f'backV{c}.npz')
 a=np.load(ROOT/f'backV{c}.npz')['qpos']
 x=(1.22*a[:,12]-a[:,13])/RAD
 print(c,round(r['mechanical_limit_over_deg'],4),round(x.max(),2),round(r['maximum_abs_rad_s'],2),round(r['peak_ground_N']),r['hold_s'],r['stance_last_second'],flush=True)
if __name__=='__main__':
 args=[(h,r,.54,i)for i,(h,r)in enumerate(((-36,210),(-38,240),(-39,270),(-37,315),(-39,315),(-36,296)))]
 with Pool(3)as p:p.map(scorearg,args)
