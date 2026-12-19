import zipfile,hashlib,json,csv,io,os,numpy as np,tempfile,subprocess,sys
from pathlib import Path
from xml.etree import ElementTree as ET
z=zipfile.ZipFile('P6B_FDM.zip');r=zipfile.ZipFile('P6.zip');s=zipfile.ZipFile('P6_First_Print.zip')
get=lambda f:z.read('P6B_FDM/'+f)
getr=lambda f:r.read('P6/'+f)
sha=lambda a:hashlib.sha256(a).hexdigest()
for p in ['00_fit.3mf','01_ankle.3mf','left_foot.stl']:
 assert s.read('P6_First_Print/'+p)==get(('plates/'if p.endswith('3mf')else 'print/')+p)
for name in ['打印件清单.csv','分盘清单.csv']:
 rows=list(csv.reader(io.StringIO(get(name).decode('utf-8-sig'))))[1:]
 for row in rows:
  assert sha(get(row[0]))==row[-1],row[0]
  if name.startswith('分'):
   plate=zipfile.ZipFile(io.BytesIO(get(row[0])));mesh=ET.fromstring(plate.read('3D/3dmodel.model'))
   assert len(mesh.findall('.//{*}item'))==int(row[3])
   assert b'SM30BL P6' in plate.read('3D/3dmodel.model')
   if row[0][7:9] in ('07','08'):assert get(row[0])==getr('probe/'+row[0].replace('.3mf','_seat.3mf'))
   else:assert get(row[0])==getr(row[0])
 print(name,len(rows))
assert get('simulation/seat.mass.json')==getr('simulation/seat.mass.json')
for x in json.loads(getr('probe/change.json'))['records']:
 assert sha(get('print/'+x['part']+'.stl'))==x['print_sha256'] and sha(getr('probe/cad/'+x['part']+'.stl'))==x['asset_sha256']
for k in ['getup','limit','walk']:
 assert sha(getr('media/'+k+'.mp4'))==sha(Path('P6/media/'+k+'.mp4').read_bytes())
for k in ['ff','fb','prone','back','fl','fr','left','right','afterwalk']:
 b='probe/runs/'+k;assert sha(getr(b+'.npz'))==json.loads(getr(b+'_cad.json'))['sha256']
print('hashes checked')
with tempfile.TemporaryDirectory()as d:
 r.extractall(d)
 subprocess.check_call([sys.executable,'-B','probe/summary.py'],cwd=d+'/P6')
 subprocess.check_call([sys.executable,'-B','-c',"""from evaluate import *
a=run(dict(case='back',seat=True,tuned=True))
assert a['getup']and a['settle']==4.88
print('fresh extract rear stand OK')"""],cwd=d+'/P6')
