from optimize import *
import argparse
def locked(xml,k,c,h):
 tmp=D/f'fix{os.getpid()}.xml'
 build(xml,k,c,h,filename=tmp);root=ET.parse(tmp);tmp.unlink()
 key=root.find('.//key');q=np.delete(np.fromstring(key.get('qpos'),sep=' '),[12,23]);sag=(3.293866+.024)*G*.5/k
 q[2]-=sag;key.set('qpos',' '.join(map(str,q)))
 for side in ['left','right']:
  n=root.find(f'.//body[@name="{side}_shoe"]')
  v=np.fromstring(n.get('pos'),sep=' ');v[2]+=sag
  n.set('pos',' '.join(map(str,v)));n.remove(n.find('joint'))
 return mj.MjModel.from_xml_string(ET.tostring(root.getroot(),encoding='unicode'))
def verify(n,xml=B10,out=None,alltests=True):
 x=np.load(D/(n+'.npz'));k,c,h,rate=[float(x[a])for a in ['k','c','h','rate']];params=x['x']
 results={}
 tests=[('spring',.001,3.,False),('smooth',.001,3.,True),('half',.0005,3.,False),('locked',.001,3.,False),('direct',.001,3.,False),('settled',.001,6.,False),('stiff',.001,3.,False),('loss',.001,3.,False)]
 for label,dt,s,linear in tests if alltests else tests[:3]:
  if label=='direct':m=mj.MjModel.from_xml_path(str(xml))
  elif label=='locked':m=locked(xml,k,c,h)
  else:m=build(xml,k*(1.1 if label=='stiff'else 1),c*(2 if label=='loss'else 1),h,dt=dt)
  t=Rig(m,settle=s)
  u=pulse(t,params,rate)
  r=t.run(u,exact=True,linear=linear,name=n+'_replay' if label=='spring' else None)
  r.update(dt=dt,settle=s);results[label]=r
  print(n,label,*(round(r['jump'][i],3)for i in ['rise_mm','clearance_mm','flight_ms']),*[round(r[i],3)for i in ['out_deg','end_tilt_deg','end_v_m_s','other_contacts','n_flights','speed_rad_s']],flush=True)
 (D/((out or n)+'_summary.json')).write_text(json.dumps(results,indent=2,default=lambda x:x.tolist())+'\n')
if __name__=='__main__':
 ap=argparse.ArgumentParser();ap.add_argument('name');ap.add_argument('--xml',default=B10,type=Path);ap.add_argument('--quick',action='store_true');a=ap.parse_args();verify(a.name,a.xml,alltests=not a.quick)
