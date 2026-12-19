from runone import *
def runpick(p):
 import validate_recovery as v
 class Adjustable(Controller):
  def __init__(self,m):
   opt=json.load(open('opts1.json'));opt['prone']['feedback'][0]=p[0];opt['prone']['hip_offset']=p[1]
   super().__init__(m,gains=opt)
 v.Controller=Adjustable
 s=v.run('prone',sec=9.)
 print(p,s['phase'],s['stance_last_second'],s['hold_s'],round(s['mechanical_limit_over_deg'],2),round(s['peak_ground_N']),np.round(s['peak_5ms_rail_LR_N'],1),flush=True)
if __name__=='__main__':
 with Pool(3)as pool:pool.map(runpick,[(x,t)for x in [15,16,17,18,20]for t in [0,7,-7]])
