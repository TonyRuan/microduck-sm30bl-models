from surface import *
from verify import run,batch
tests={
 'rear_tray':[.743,.713],
 'left_yaw_roll':[.18,.215],
 'right_yaw_roll':[.145,.185],
 'left_roll_pitch':[.34,.49,.53],
 'right_roll_pitch':[.34,.49,.53]
}
if __name__=='__main__':
 import traceback
 for k in sys.argv[1:]:
  for t in tests[k]:
   try:make(k,t)
   except:traceback.print_exc()
 for k in sys.argv[1:]:
  for t in tests[k]:batch(here/'trial'/(k+'_%.4f'%t),0)
