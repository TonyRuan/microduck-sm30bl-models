from cut import *
def validate(s,t):
 obj=Shell(s,38)
 rec=json.loads((D/f'v38_{t}/head_{s}.json').read_text())
 w=obj.generate(t/100.)
 assert len(w)==len(rec['windows'])
 obj.export(w,'selected')
 m=tr.load(D/f'selected/head_{s}.stl');M=m.apply_transform(obj.X)
 ct=cKDTree(M.vertices).query(obj.contact)[0]
 assert ct.max()<.0001
 removed=md.Manifold.batch_boolean([c[2]for c in w],md.OpType.Add)
 k=mesh(removed)
 gap=tr.proximity.closest_point(k,obj.contact)[1].min()
 pair=min(x[2].min_gap(y[2],20)for i,x in enumerate(w)for y in w[i+1:])
 keep={name:removed.min_gap(guard,300) for name,guard in obj.keep.items()}
 print(s,round(gap,3),pair,keep)
 r=dict(ncontact=len(ct),max_contact_error_mm=ct.max(),min_ground_patch_to_cut_mm=gap,min_new_window_gap_mm=pair,distances_to_keepout_mm=keep,source=f'v38_{t}',threshold=t/100,sha256=hashlib.sha256((D/f'selected/head_{s}.stl').read_bytes()).hexdigest())
 (D/f'selected/validation_{s}.json').write_text(json.dumps(r,indent=1))
 print([(el['view'],round(el['vol']),round(el['rho'],3)) for el in rec['windows']])
if __name__=='__main__':validate('L',30);validate('R',40)
