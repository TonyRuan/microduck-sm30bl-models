from package import *
a=read(H/'assembly.json')['steps']
k=H/'合拢检查.csv'
rows=[next(csv.reader(k.open(encoding='utf-8-sig')))]
for q in a:
 rows.append([q[x]for x in ['step','moving_components','fixed_components','already_installed_bolts','end_mm','step_mm','poses','peak_mm3']]+['是'if q['peak_mm3']>1e-4 else '否'])
table(k,rows)
v=V/'video.py'
v.write_text(v.read_text().replace("HERE/'scene.xml'","HERE/'balance.xml'").replace('verify_walk.py','verify.py'))
for src,file in [('p1_p1','p1'),('balance_tuned','balance')]:
 a=read(E/(src+'.json'));t=np.load(E/(src+'.npz'))
 F=t['contact'][:,:,0].sum(1)<.1
 assert np.diff(np.where(np.diff(np.r_[0,F,0]))[0])[::2].max()==1
 print(a['sec'],a['positive_work_J'])
print('Total masses',sum(a['mass_g']for a in read(E/'mass.json')))
