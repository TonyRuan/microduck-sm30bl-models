from pathlib import Path
import sys,hashlib,copy
here=Path(__file__).resolve().parent
S=here.parent/'simulation'
sys.path.insert(0,str(S))
from rebuild import read,change,ET,np,vec,preload,json
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
base=read(S/'balance.mass.json')
new=copy.deepcopy(base);records=[];xml=ET.parse(S/'balance.xml')
for n in ('left_thigh','right_thigh','neck_front'):
 a=next(x for x in new if x['key']==n)
 t=read(here/'checks'/(n+'_slice.json'));h=read(here/(n+'.json'))
 assert digest(here/'print'/(n+'.stl'))==t['sha256']==h['print_sha256']
 assert digest(here/'cad'/(n+'.stl'))==h['cad_sha256']
 records.append(dict(part=n,prior_g=a['mass_g'],now_g=t['mass'],print_sha256=t['sha256'],asset_sha256=h['cad_sha256']))
 a.update(mass_g=t['mass'],com_cad_mm=h['com_cad_mm'],unit_inertia_m2=h['unit_inertia_m2'])
 x=xml.find(f'.//mesh[@file="assets/{n}.stl"]')
 x.set('file','../probe/cad/'+n+'.stl')
xml.getroot().set('model','P6_seat_experiment')
change(xml,new,base);p=S/'seat.xml';xml.write(p,encoding='utf-8',xml_declaration=True);preload(p)
(S/'seat.mass.json').write_text(json.dumps(new,indent=1))
(here/'change.json').write_text(json.dumps(dict(records=records,mass_g=sum(x['mass_g']for x in new),xml=digest(p)),indent=1))
print(records)
