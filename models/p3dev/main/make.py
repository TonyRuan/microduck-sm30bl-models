from init import *
from rebuild import change,ET,vec,np
import copy as copier,trimesh as tm
def prep():
 source=B2/'simulation'
 for e in ['bounds.json','tuned.json','verify.py','requirements.txt','feedback.py','series.py','foot.py','duck_env.py','residual_test.py','video.py','p1.xml','p1.json']:
  copy(source/e,S/e)
 copy(D/'rebuild.py',S/'rebuild.py')
 shutil.copytree(source/'assets',S/'assets',dirs_exist_ok=True)
 copy(source/'balance.xml',S/'p2.xml');copy(source/'tuned.json',S/'p2.json')
 for f in ['balance_tuned','p1_p1']:
  copy(B2/('checks/'+f+'.json'),E/('ref_'+('p2'if f=='balance_tuned'else 'p1')+'.json'))
def build(src,name='balance',estimate=0):
 root=ET.parse(S/'p2.xml')
 root.getroot().set('model','MicroDuck_SM30BL_P3')
 old=read(B2/'checks/mass.json');parts=copier.deepcopy(old)
 (S/'assets/P3').mkdir(exist_ok=True)
 for a in parts:
  k=a['key']
  if k in ['body_L','body_R','face']:
   a['mass_g']=read(E/'slicing'/(k+'.json'))['mass']
  if k not in ['left_shin','right_shin']:continue
  row=read(src/(k+'.json'))
  assert abs(row['shift'][1])==10
  for j in ['mass_g','com_cad_mm','unit_inertia_m2']:a[j]=row[j]
  a['mass_g']+=estimate
  anchor=-np.fromstring(root.find('.//geom[@name="vis_'+k+'"]').get('pos'),sep=' ')*1e3
  base='assets/P3/'+k+'.stl';col='assets/P3/col_'+k+'.stl'
  copy(src/(k+'.stl'),S/base)
  tm.load(S/base).apply_translation(-anchor).convex_hull.export(S/col)
  for key,file in [(k,base),('col_'+k,col)]:root.find('asset/mesh[@name="'+key+'"]').set('file',file)
  if name=='balance':
   copy(src/'print'/(k+'.stl'),out(k))
   copy(src/(k+'.json'),E/'geometry'/(k+'.json'))
 change(root,parts,old)
 root.write(S/(name+'.xml'),encoding='utf-8',xml_declaration=True)
 write(E/('mass.json' if name=='balance'else name+'_mass.json'),parts)
if __name__=='__main__':
 if sys.argv[1]=='test':
  prep();build(R/'p2study/layout/d10_x0','estimated',4.)
 else:build(Path(sys.argv[1]).resolve())
