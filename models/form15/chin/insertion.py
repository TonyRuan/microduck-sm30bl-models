"""Conservative continuous sweep of the *new volume* relative to original assembly paths. mm."""
from shape import *
import csv
layout=read(ROOT/'compact_small/outputs/frame/placement.json')
rows=list(csv.reader((A/'kit/装配顺序_full15.csv').open(encoding='utf-8-sig')))
lip=tr.load_mesh(D/'cad/contact_only.stl')
lips={('head_L' if p.center_mass[1]>0 else 'head_R'):solid(p) for p in lip.split(only_watertight=False)}
def ray(h,d):
 n=np.array(d,float);n/=np.linalg.norm(n)
 return M.cylinder(170,3.05,3.05,64).transform(tr.geometry.align_vectors([0,0,1],n)[:3]).translate(h-15*n)
def run():
 results={}
 for seq in (35,36,37):
    row=next(r for r in rows if r and r[0]==str(seq));key=row[2]
    d=np.fromstring(row[6],sep=' ');d/=np.linalg.norm(d)
    sign=-1 if seq==35 else 1
    # Swept region of the moving lip over 230 mm. Reverse when the obstacle is moving.
    pairs={}
    if seq<37:
       for k in head:
        if k in (key,'face') or (seq==35 and k=='head_L'):continue
        m=mesh(k)
        if masses[k]['body']=='mouth_link':m.apply_transform(motion(20))
        pairs['moving_lip / '+k]=(lips[key],solid(m),d)
    if seq==36:
       pairs['moving_lip / fixed_lip']=(lips[key],lips['head_R'],d)
       pairs['fixed_lip / moving_original_L']=(lips['head_R'],solid(mesh('head_L')),-d)
    if seq==37:
       for k,L in lips.items():pairs[k+' / face']=(L,solid(mesh('face')),-d)
    result={}
    for k,(p,b,vec) in pairs.items():
       sw=(p+p.translate(vec*230)).hull()
       gap=sw.min_gap(b,50)
       overlap=float((sw^b).volume()) if gap<1e-4 else 0
       result[k]=[gap,overlap]
    if seq<37:
       port=layout['skin_ports']['head_a' if seq==35 else 'head_b']
       holes=port['holes'];norm=port['normal']
    else:
       holes=[(np.array([81.25,s*31,z])+layout['official_trunk_shift_before_scaling'])*layout['scale']for s in [1,-1]for z in [124.5,139.]]
       norm=[1,0,0]
    tools=[]
    for h in holes:
       pin=ray(np.array(h),norm)
       tools.append(min(L.min_gap(pin,50)for k,L in lips.items()if seq>35 or k=='head_R'))
    results[seq]=dict(name=key,vector=d.tolist(),mouth=20 if seq<37 else 0,travel_mm=230,min_gap_mm=min(p[0]for p in result.values()),pairs_gap_overlap=result,tool_clearances_mm=tools)
    print(seq,sorted(result.items(),key=lambda p:p[1][0])[:3],tools,flush=True)
 (D/'stats/insertion.json').write_text(json.dumps(results,indent=2))
if __name__=='__main__':run()
