from review import *
from report import single
from shutil import copyfile
src=E/'p1.stl';dest=path(k,'p1')
dest.parent.mkdir(exist_ok=True,parents=True)
copyfile(src,dest)
r=read(D/'summary.json')
a=single(k,'p1')
assert a['print_sha256']==read(E/'vp1/report.json')['sha256']
a['mouth_check']=read(E/'vp1/report.json')['gap']
r[k]=a
save(D/'summary.json',r)
print('release',a['print_sha256'],a['min_ratio'],a['volume_mm3'])
