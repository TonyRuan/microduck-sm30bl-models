from common import *
B2=R/'p2study/MicroDuck_P2';B1=R/'release15/MicroDuck_SM30BL_P1'
if __name__=='__main__':
 for f in ('print','gauges','licenses'):
  shutil.copytree(B2/f,K/f,dirs_exist_ok=True)
 for k in ('left_foot','right_foot'):copy(B2/'trial_parts'/(k+'.stl'),P/(k+'.stl'))
 for f in ['五金清单','装配顺序','预装螺母','舵机标定记录']:copy(B2/'hardware'/(f+'.csv'),K/'guide'/(f+'.csv'))
 for k in list(num)+gauge:
  if not out(k).is_file():continue
  old=B1/'checks/slicing'/(k+'.json')
  if old.exists()and read(old)['sha256']==sha(out(k))and read(old)['profile']==profile(k):copy(old,E/'slicing'/old.name)
 for k in ('face','body_L','body_R','head_L','lower_bill','right_yaw_roll'):print(k,profile(k))
