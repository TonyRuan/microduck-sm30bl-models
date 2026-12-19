from trim import *
import os
R=D.parent
read=lambda p:json.loads(p.read_text())
assets=read(R/'fit_42/assembly/parts.json')
param=read(R/'fit_42/training/model/parameters.json')
for name in ('pod','full'):
 m=mj.MjModel.from_xml_path(str(D/'model'/(name+'.xml')));d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 loc={}
 for b in range(1,m.nbody):
  k=m.body(b).name
  anchor=param['joints'][k[:-5]]['anchor_CAD_mm'] if k!='torso' else param['neutral_root_cad_mm']
  A=np.eye(4);A[:3,:3]=d.xmat[b].reshape(3,3);A[:3,3]=d.xpos[b]*1e3-A[:3,:3]@anchor;loc[k]=A
 out=[];valid={p['name'] for p in read(D/'model'/(name+'.json'))}
 files={k:D/g/'cad'/(k+'.stl') for g in ['head','frame','joint'] for k in read(D/g/'mass.json')};files['face']=D/'model/face.stl'
 for o in assets:
  key=o['part'];n=o['name']
  if n not in valid and not (key=='REF_SM30BL_shaft' and n.split('__')[0]+'_link' in loc):continue
  b=o['motion']+'_link' if o['motion'] else 'torso'
  out.append([key,os.path.relpath(files.get(key,R/o['mesh']),D),o['color'],(loc[b]@o['matrix']).tolist()])
 if name=='pod':
  for j,col in zip(['hood','bill','face','hardware'],[[.86,.84,.78],[1,.4,.03],[.03,.135,.166],[.12,.16,.18]]):
   out.append(['pod_'+j,'pod/cad/pod_'+j+'.stl',col,loc['neck_pitch_link'].tolist()])
 (D/'model'/(name+'_pose.json')).write_text(json.dumps(out))
