from verify import *
if __name__=='__main__':
 sys.path.append('/tmp/microduck-cad-env/lib/python3.12/site-packages')
 from cadcheck import Guard
 g=Guard(P6/'simulation/balance.xml')
 for name in sys.argv[1:]:
  x=np.load(name+'.npy')
  res,a=run(x,hold=.8);save(name+'.json',res);np.savez_compressed(name+'.npz',**a)
  print(name,res['up'],np.round([res[s].max()for s in ('max_speed','drive_speed','stop_Nm','peak5_head','peak5_ground','speed')],4))
  t,j=np.unravel_index(np.argmax(abs(a['vel'][2000:,6:])),(len(a['qpos'])-2000,15));print('speed peak',t,j)
  y=g.audit(a['qpos'][2000::5]);save(name+'_cad.json',y)
  print('CAD',y['clashes'],{k:[min(v)*5,max(v)*5]for k,v in y['hits'].items()},flush=True)
