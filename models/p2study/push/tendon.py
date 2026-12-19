from alternatives import *
import xml.etree.ElementTree as ET
def tendon(xml,kk,gap,radius):
 root=ET.parse(xml)
 for tag in root.findall('asset/mesh'):tag.set('file',str((xml.parent/tag.get('file')).resolve()))
 tendons=ET.SubElement(root.getroot(),'tendon')
 for s,sign in [('left',1),('right',-1)]:
  slack=DEG*(-36.9-radius*3.7+gap)
  f=ET.SubElement(tendons,'fixed',name=s+'_extensor',springlength='-4 '+str(slack),stiffness=str(kk))
  ET.SubElement(f,'joint',joint=s+'_knee',coef=str(sign))
  if radius: ET.SubElement(f,'joint',joint=s+'_ankle',coef=str(-radius*sign))
 tmp=D/f'tendon_{os.getpid()}.xml'
 try:
  root.write(tmp,encoding='utf-8',xml_declaration=True)
  t=variant(tmp,gram=10.)
 finally:tmp.unlink(missing_ok=True)
 return t
if __name__=='__main__':
 x=np.load('p240.npz')['x'];out=[]
 for k in [2,4,6,8]:
  for g in [-4.,0.,5.]:
   for r in [0,.4,.8,1.2]:
    t=tendon(S/'balance.xml',k,g,r)
    a=replay(t,x)
    out.append(dict(k=k,g=g,r=r,**a))
    print(k,g,r,*[round(a[z],3) for z in ['rise_mm','clearance_mm','out','end','ankle_sat','knee_sat','speed']],flush=True)
 (D/'tendon.json').write_text(json.dumps(out,indent=2)+'\n')
