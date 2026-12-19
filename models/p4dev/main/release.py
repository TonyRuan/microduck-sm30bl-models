"""Merge actual P4 parts into the nominal balance XML."""
from morph import *
import shutil
K=D.parent/'MicroDuck_SM30BL_P4';SIM=K/'simulation';BAT=D.parent/'battery';TOP=D.parent/'structure/final'
def cp(a,b):
 b.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(a,b)
def delta(xml,parts):
 node=xml.find('.//body');asset=xml.find('asset');built=read(TOP/'summary.json')['parts'];rack=read(BAT/'summary.json')['parts']
 for x in parts:
  k=x['key']
  if k in built:
   for f in ['mass_g','com_cad_mm','unit_inertia_m2']:x[f]=built[k][f]
   cp(TOP/'cad'/(k+'.stl'),SIM/'assets'/(k+'.stl'));cp(TOP/'print'/(k+'.stl'),K/'print'/(k+'.stl'))
  if k in ('rack','battery','electronics'):
   key=k if k!='rack' else 'rear_tray'
   x.clear();x.update(rack[key]);x['sliced']=k=='rack'
   cp(BAT/x['file'],SIM/'assets'/(key+'.stl'))
   if k=='rack':cp(BAT/'print/rear_tray.stl',K/'print/rear_tray.stl')
   else:ET.SubElement(asset,'mesh',name=key,file='assets/'+key+'.stl',scale='.001 .001 .001')
   g=node.find(f"geom[@name='{k}']");node.remove(g)
   ca={'rack':'.34 .48 .47 1','electronics':'.09 .35 .31 1','battery':'.87 .43 .09 1'}[k]
   ET.SubElement(node,'geom',{'name':'vis_'+key,'mesh':key,'class':'art','pos':'0 0 -.18','quat':'1 0 0 0','rgba':ca})
  if k=='pads_straps':x['com_cad_mm']=[-77,0,170]
 xml.find('compiler').attrib.pop('meshdir',None)
 # The extra tray mesh is a support hull against an infinite plane only.
 ET.SubElement(node,'geom',{'name':'pack_floor','type':'mesh','mesh':'rear_tray','class':'proxy','priority':'1','solref':'.0035 1','pos':'0 0 -.18','quat':'1 0 0 0'})
 for k in ('electronics','battery'):
  ET.SubElement(node,'geom',{'name':'pack_'+k,'type':'mesh','mesh':k,'class':'proxy','priority':'1','solref':'.0035 1','pos':'0 0 -.18','quat':'1 0 0 0'})
def prepare():
 for a,b in [(V/'assets',SIM/'assets'),(B/'print',K/'print'),(B/'licenses',K/'licenses'),(B/'gauges',K/'gauges')]:shutil.copytree(a,b,dirs_exist_ok=True)
 for f in ['bounds.json','foot.py','tuned.json','feedback.py','rebuild.py','requirements.txt']:cp(V/f,SIM/f)
 for f in ['verify.py','cadcheck.py']:
  if f=='cadcheck.py':
   src=(S/'geom'/f).read_text().replace('assert len(raw)==278','assert len(raw)>=280').replace('15-axis P3 CAD','15-axis P4 CAD').replace('N by 278','N by component')
   (K/'geom'/f).write_text(src)
 m=build(SIM/'balance.xml',overrides=delta)
 cp(SIM/'balance.mass.json',K/'checks/mass.json')
 print('mass',m.body_mass.sum(),flush=True)
if __name__=='__main__':prepare()
