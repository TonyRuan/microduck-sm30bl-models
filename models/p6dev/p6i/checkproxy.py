from testproxy import *
S=H/'P6/simulation'
tmp=S/'compare.xml';shutil.copyfile(D/'preproxy/seat.xml',tmp);o=run(tmp);tmp.unlink();v=run(S/'seat.xml')
m=mj.MjModel.from_xml_path(str(S/'seat.xml'));d=mj.MjData(m)
out={}
for side,j,sign in [('left',3,1),('right',13,-1)]:
 assert not v[side]
 out[side]=dict(legacy_first_grid_hit_deg=o[side][0][0]*sign,travel=[-86*sign,50*sign],n=545,hits=0)
 for mode in ['thigh','hip_F01']:
  lo=50.;hi=53.
  for i in range(23):
   ang=.5*(lo+hi);d.qpos[2]=1;d.qpos[7:]=0;d.qpos[7+j]=np.deg2rad(ang*sign);mj.mj_forward(m,d)
   if any(any((side+'_knee_'+mode) in m.geom(k).name for k in q.geom)for q in d.contact):hi=ang
   else:lo=ang
  target=read(D/'knee/points.json')[side][mode]['first_contact_deg'];print(side,mode,sign*hi,target);assert abs(sign*hi-target)<.001
  out[side][mode]=dict(contact_deg=sign*hi,reference_deg=target)
save(H/'data/knee_proxies.json',out)
