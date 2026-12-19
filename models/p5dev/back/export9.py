from release9 import *
import release9 as rr
import analyze7 as an
import shutil
if __name__=='__main__':
 init9();an.init7()
 for a in sys.argv[1:]:
  name='candidate'+a;u=rr.u0 if a=='8'else expanded(json.load(open('release9.json'))[int(a[1:])][1])
  an.register(u,name)
  an.pack(u,name);shutil.copyfile('interim/back_policy.py',name+'/back_policy.py')
