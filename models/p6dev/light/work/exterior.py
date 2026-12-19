from arrange import *
T=D.parents[1]/'P6D_Skins'
plates['02_face']=(1,'前面板',[('face',0,0)])
import arrange
arrange.L=T/'plates'
k='02_face'
p=make(k);verify(k);s=sliceone(k)
copy(E/'slicing/02_face.json',T/'checks/02_face.json')
(E/'slicing/02_face.json').unlink()
for k in ['09_body','10_bill','11_head_L','12_head_R']:
 verify(k);copy(E/f'slicing/{k}.json',T/f'checks/{k}.json')
q=[p]+read(E/'plates.json')[9:]
write(T/'checks/plates.json',q)
for f in (T/'print').glob('*.stl'):
 assert sha(f)==sha(out(f.stem))
 copy(E/f'slicing/{f.stem}.json',T/f'checks/{f.stem}.json')
a=table(K/'分盘清单.csv')
csvfile(T/'分盘清单.csv',[a[0],['plates/02_face.3mf','前面板',1,1,profiles[s['profile']],s['layers'],*[round(s['mass'],2)]*3,round(p['margin'],2),'face ×1',p['sha256']]]+a[-4:])
a=table(K/'打印件清单.csv');csvfile(T/'打印件清单.csv',[a[0]]+[row for row in a[1:] if (T/row[0]).is_file()])
print(sum(read(T/'checks'/(r['id']+'.json'))['total_g']for r in q))
