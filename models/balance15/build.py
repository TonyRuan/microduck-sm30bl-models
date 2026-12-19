import scan as s, top, shutil, hashlib
from scan import D,S,mj,np,json,sys
from pads import vec,path,E
from select_best import params
O=D/'study/simulation';M=O.parent/'metrics'
save=lambda p,z:p.write_text(json.dumps(z,indent=2,ensure_ascii=False,allow_nan=False,default=lambda v:v.tolist())+'\n')
def export(src,v,label,change=True):
 doc=E.parse(src);db={p.name[:12]:p.name for p in (O/'assets').glob('*.stl')}
 for m in doc.findall('asset/mesh'):
  a=hashlib.sha256((src.parent/m.get('file')).read_bytes()).hexdigest()[:12]
  m.set('file','assets/'+db[a])
 s.init(file=src)
 if change:
  s.orient(*params(v)[:6])
  key=doc.find('.//key')
  key.set('qpos',' '.join(map(str,s.m.key_qpos[0])))
  key.set('ctrl',' '.join(map(str,s.m.key_ctrl[0])))
 doc.getroot().set('model','SM30BL_'+label)
 E.indent(doc);doc.write(O/(label+'.xml'),encoding='utf-8',xml_declaration=True)
def build(idx):
 v=top.load('full_lite_plain0')[idx]
 save(M/'candidate.json',v)
 export(path(None),v,'balance')
 export(path(None),v,'wide',False)
 export(S/'simple.xml',v,'narrow')
 meta=json.loads((S/'full_control.json').read_text())
 for k,z in json.loads(v['ctrl']).items():meta['parameters'][int(k)]=z
 meta['period_s']=meta['parameters'][0]
 meta.update(source='balance15',search='whole body',pitch_trim=-v['t'])
 save(O/'tuned.json',meta)
 lim=json.loads((S/'limits.json').read_text())
 lim.update(left_hip_yaw=[-5,5],right_hip_yaw=[-5,5],left_hip_pitch=[-39,4],right_hip_pitch=[-5,39],left_knee=[-53,-7],right_knee=[7,53],left_ankle=[-10,16],right_ankle=[-16,10],neck_pitch=[-15,6],head_pitch=[-16,8])
 save(O/'bounds.json',lim)
 print(v)
if __name__=='__main__':build(int(sys.argv[1]))
