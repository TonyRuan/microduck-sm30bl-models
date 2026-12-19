from with_guard import *
from by_motor import balance
from grip_modified import grip
import trimesh as tm,sys
top=D.parent
def components(gear,knees,skid):
 mods=[{k:v for k,v in a.items() if k in ('body','key','stl')} for a in bracket if 'stl'in a] if skid else []
 if gear:
  # Support hulls: A and BC pitch-parallel conservative addendum cylinders. FCL gear mesh assessed separately.
  mods.append(dict(key='neck_pitch/F03_drive_cheek',body='torso'))
  for k,node in [('neck_front','neck_pitch_link'),('D','torso'),('A','torso'),('BC','neck_pitch_link')]:
   row=dict(key=k,body=node)
   if k in ('A','BC'):
    x,z,r,y1,y2=(52.85902,218.247952,15.6,26.9,39.4) if k=='A' else (86.45902,218.247952,20.4,31.65,49.65)
    row['xyz_mm']=[[x+r*np.cos(t),y,z+r*np.sin(t)]for y in (y1,y2)for t in np.arange(0,6.28318,.025)]
   else:row['xyz_mm']=tm.load(top/'gear/cad'/(k+'.stl')).vertices
   mods.append(row)
 if knees:
  for side in ('left','right'):
   for key in ('arm','post_A','post_B','collar'):
    mods.append(dict(key=side+'_'+key,body=side+('_hip_pitch_link' if key=='post_A' else '_knee_link'),xyz_mm=tm.load(top/'knee/cad'/(side+'_'+key+'.stl')).vertices))
 return mods
def compute(tag):
 gear=tag in ('all15','reducer','rocker')
 mods=components(gear,tag!='reducer',tag!='reducer')
 if tag.startswith('rock'):
  mods.append(dict(key='trunk',body='torso',xyz_mm=tm.load(D/'rails/trunk.stl').vertices))
 d=Duck(mods,xml=top/'models'/(tag+'.xml'))
 results=[]
 for n,h in [(5,0),(0,0),(-5,0),(-8,0),(-10,0),(-12,0),(-15,0),(-20,0),(-25,0),(-30,5),(-35,10)]:
  d.pose(n=n,h=h)
  for row in d.anchors():
   rec=d.loads(row);a=balance(d,rec,.05,(0.,.15,.30),split=True)['results']
   results.append(dict(n=n,h=h,ground_normal=rec['normal'],angle=rec['body_pitch_deg'],pose=rec['pose_qpos'],closure=rec['face_support_clearance'],contact=rec['contact'],solutions=a))
   print(tag,n,h,[round(r['min_peak_nm'],3) if r['min_peak_nm'] is not None else None for r in a],a[0].get('peak_axis'),rec['contact'],flush=True)
 g=grip(d,tag!='reducer')
 for v in g['loads']:v['motor_Nm']=v['torque_Nm']*.980665/d.ctrl_limits
 save(top/'tests'/(tag+'_contact.json'),dict(poses=results,grip=g,weight_N=d.weight,axes=d.joints))
if __name__=='__main__':compute(sys.argv[1])
