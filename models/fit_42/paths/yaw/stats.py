"""Match parent revision to lateral-entry geometry, never mixing reference hashes."""
from common import *
from service import peak_response,LOADS
from scipy.linalg import eigvalsh
def compare():
 seq=read(LOADS)['sampled']
 rows=[]
 for h in (1.4,1.05):
    for name in ('left_yaw_roll','right_yaw_roll'):
        fname=f'{name}_{h}.json'
        before=read(ROOT/'review_42/stiffness'/fname);after=read(D/fname)
        assert before['file_sha256']==hashfile(STOCK/(name+'.stl'))
        assert after['file_sha256']==hashfile(REV/(name+'.stl'))
        both=[before,after]
        assert np.allclose(before['rigid_patch_origin_neutral_xyz_mm'],after['rigid_patch_origin_neutral_xyz_mm'])
        K1,K2=[np.array(s['common_carriage_stiffness_N_mm_rad']) for s in both]
        forces=np.array([10.,10.,20.])
        a,b=[np.diag(np.linalg.inv(k))[:3]*forces for k in (K1,K2)]
        tests=seq[name];w=np.array([r['neutral_coordinates_force_N']+r['neutral_coordinates_moment_Nmm'] for r in tests])
        first,last=[peak_response(k,w,tests) for k in (K1,K2)]
        row=dict(name=name,dx=h,old_mm=a.tolist(),new_mm=b.tolist(),change_percent=(100*(a/b-1.)).tolist(),
           worst_generalized_stiffness_ratio=float(eigvalsh(K2,K1).min()),old_service=first,new_service=last,
           detached_mm3=[s['omitted_detached_mm3'] for s in both],tetrahedra=[s['tetrahedra'] for s in both])
        print(name,h,'rigid mm',a.round(3),b.round(3),'K%',np.round(row['change_percent'],1),'97 load mm',first['peak_xyz_shift_mm']['value'],last['peak_xyz_shift_mm']['value'],'worst K',row['worst_generalized_stiffness_ratio'])
        rows.append(row)
 out('vs_review_42.json',rows)
if __name__=='__main__':compare()
