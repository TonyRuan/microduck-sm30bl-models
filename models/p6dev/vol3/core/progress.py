from optimize import *
import shutil
choices=dict(rear_tray=.52,trunk=.532,left_yaw_roll=.215,right_yaw_roll=.145,left_roll_pitch=.49,right_roll_pitch=.53)
def copy(k,t):
 p=here/'trial'/(k+'_%.4f'%t)
 for d in ['cad','print']:shutil.copyfile(p/(d+'.stl'),here/d/(k+'.stl'))
if __name__=='__main__':
 for k,t in choices.items():copy(k,t)
