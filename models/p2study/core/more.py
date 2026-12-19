from package import *
assembly()
for name,source in [('elastic','push/bounce/report'),('impact','foot/compare')]:
 target=K/name
 shutil.copytree(D.parent/source,target,dirs_exist_ok=True)
 f=target/'README.md';f.write_text(f.read_text().replace('/path/to/b10.xml','../simulation/balance.xml'))
z=read(D/'results_g90.json')
for x in z:x.update(case='balance',profile='tuned')
save(E/'sweep.json',z)
for l in (-5,-10):
 ii=[v for v in z if v['tag']=='random' and v['lag']==l];print(l,len(ii),sum(v['stop']=='time'for v in ii),max(abs(v['dy'])for v in ii))
s=(D/'finalbatch.py').read_text()
s="""from verify import run,save,O,mp,sys
def trial(x):
 case,p,tc,t,ratio,lag,mu,g,speed,seed,_=x
 return run((case,p,ratio,lag,mu,g,speed,tc),False,t,seed)
""" + s[s.index('def call'):]
(V/'series.py').write_text(s.replace("name=sys.argv[1]","name='tuned'").replace("case='b10'","case='balance'").replace("show(x);save(D/('results_'+name+'.json'),res)","save(O/'sweep.json',res)"))
for nm in ['p1.json','tuned.json']:print(nm,read(V/nm)['parameters'][0])
for key,path,rgb,m,n in read(R/'release15/pose.json'):
 if n.startswith('left') and ('ankle' in n or 'foot' in n or 'shin' in n):print(key,n,np.asarray(m)[:3,3])
