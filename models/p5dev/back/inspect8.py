from analyze7 import *
init7()
for arg in sys.argv[1:]:
 name,index=arg.split(':')
 v=json.load(open(name+'.json'))[int(index)]
 u=np.array(v['u'])
 ctrl=ev.nominal.copy();ctrl[:len(u)]=u
 register(ctrl,name+'ix'+index)
