from gate import *
p=Path('jump/optimize.py')
s=Path('robust.py').read_text()
s=s[:s.index('def initial(')]
s=s.replace("D.parents[1]/'p2study/MicroDuck_P2/simulation'","D.parent/'simulation'").replace('import time,json,sys','import json,argparse\nfrom replay import Probe, read, save')
s=s.replace("list(json.loads((S/'bounds.json').read_text()).values())","[read(Path(xml).parent/'bounds.json')[m.actuator(i).name]for i in range(15)]")
s=s[:s.index('   ids=np.array')] + s[s.index('   for i in range(len(z))'):]
s=s.replace('  seconds=np.sum(air','  seconds=np.sum(air')
p.write_text('"""Optional local CMA-ES search, followed by full-model checks. Does not alter released commands."""\n'+s)
vals=read(Path('jump/commands.json'))
from robust import Engine
o={}
for k,n in [('120','f12mid'),('240','r24')]:
 e=Engine(xml,rate=int(k));x=np.load(n+'.npz')['x']
 bias=np.array(vals[k])-(e.act(x[None,:],48)[0]-e.u)
 assert abs(bias-bias[0]).max()<1e-12
 o[k]=dict(x=x,bias=bias[0])
save(Path('jump/seeds.json'),o)
