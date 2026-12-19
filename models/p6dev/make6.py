from pathlib import Path
import sys,hashlib,copy
D=Path(__file__).resolve().parent
S=D/'P6/simulation'
old=D.parent/'p5dev/MicroDuck_P5/simulation'
sys.path.insert(0,str(S))
from rebuild import read,change,ET,np,vec,preload,json
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
base=read(old/'balance.mass.json')
new=copy.deepcopy(base);records=[]
for n in ('left_roll_pitch','right_roll_pitch','body_R'):
 a=next(x for x in new if x['key']==n)
 t=read(D/'P6/checks/slicing'/(n+'.json'));h=read(D/'neck/build.json' if n=='body_R' else D/'hips'/(n+'.json'))
 assert digest(D/'P6/print'/(n+'.stl'))==t['sha256']==h.get('output_print_sha256',h.get('print_sha256'))
 assert digest(S/'assets'/(n+'.stl'))==h.get('output_asset_sha256',h.get('cad_sha256'))
 records.append(dict(part=n,P5_g=a['mass_g'],P6_g=t['mass'],print_sha256=t['sha256'],asset_sha256=digest(S/'assets'/(n+'.stl'))))
 a.update(mass_g=t['mass'],com_cad_mm=h.get('asset_center_mm',h.get('com_cad_mm')),unit_inertia_m2=h.get('asset_inertia_m2',h.get('unit_inertia_m2')))
xml=ET.parse(old/'balance.xml');xml.getroot().set('model','MicroDuck_SM30BL_P6')
change(xml,new,base);key=xml.find('.//key')
q=np.fromstring(key.get('qpos'),sep=' ');q[16]=np.deg2rad(.8);key.set('qpos',vec(q))
p=S/'balance.xml';xml.write(p,encoding='utf-8',xml_declaration=True)
preload(p)
print(records)
(S/'balance.mass.json').write_text(json.dumps(new,indent=1))
(D/'P6/checks/changed.json').write_text(json.dumps(dict(records=records,P5_g=sum(x['mass_g']for x in base),P6_g=sum(x['mass_g']for x in new),xml=digest(p)),indent=1))
