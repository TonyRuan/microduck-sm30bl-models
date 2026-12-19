from motion import *
import csv
def whole(e):
    parts=read(ROOT/e/'assembly/parts.json')
    pts=[]; box={}
    for r in parts:
        m=trimesh.load_mesh(ROOT/r['mesh'])
        m.apply_transform(r['matrix'])
        pts.append(m.bounds)
        box[r['name']]=m.bounds
    return dict(size_xyz_mm=np.ptp(np.vstack(pts),axis=0).tolist(),mass_kg=read(ROOT/e/'training/model/parameters.json')['total_mass_kg'],printed_g=sum(x['mass_g'] for x in read(ROOT/e/'training/model/mass_table.json') if x['sliced']))
tot={k:whole(k) for k in ['review_42','fit_42']}
print(tot)
(R/'assembly/dimensions.json').write_text(json.dumps(tot,indent=2)+'\n')
A,B=[{r['name']:r for r in read(ROOT/k/'print/audit/mesh.json')} for k in tot]
a,b=[read(ROOT/k/'print/unit_mass_g.json') for k in tot]
rows=[]
for name,r in A.items():
 if r['sha256']==B[name]['sha256']:continue
 assert name in a
 rows.append([name,r['volume_mm3'],B[name]['volume_mm3'],round(100*(B[name]['volume_mm3']/r['volume_mm3']-1),3),a[name],b[name],round(b[name]-a[name],4)])
print(*rows,sep='\n')
with open(R/'print/改件对照.csv','w',encoding='utf-8-sig',newline='') as f:
 w=csv.writer(f);w.writerow(['名称','上一版体积 mm³','本版体积 mm³','体积变化 %','上一版切片 g','本版切片 g','切片增减 g']);w.writerows(rows)
print('total',sum(r[-1] for r in rows),'ankle',sum(v for k,v in b.items() if k.startswith('F0') or k in ('left_shin','left_foot')))
