"""Verify every retained report against the current geometry and update both stiffness tables."""
from common import *
def run():
 rows=read(D/'vs_review_42.json')
 assert len(rows)==4
 table1=[];table2=[]
 for row in read(D/'geometry.json'):
    name=row['name'];f=name+'.stl'
    assert hashfile(D/f)==hashfile(REV/f)==hashfile(D/'candidate'/f)==row['cad_sha256']
    assert hashfile(REV/'print'/f)==row['print_sha256']
    for dx in (1.4,1.05):
        key=f'{name}_{dx}.json'
        soln=read(D/key)
        assert soln['file_sha256']==row['cad_sha256']
        arr=np.diag(np.linalg.inv(np.array(soln['common_carriage_stiffness_N_mm_rad'])))[:3]*[10,10,20]
        item=next(t for t in rows if t['dx']==dx and t['name']==name)
        assert np.allclose(arr,item['new_mm'],rtol=1e-9)
    for log in ['neck.json','thin.json','islands.json']:
        assert all(t['sha256']==row['cad_sha256'] for t in read(D/log) if t['name']==name)
    print(name,'final geometry matches')
 for entry in rows:
    side='左' if entry['name'].startswith('left') else '右'
    name=f"{side}，{entry['dx']:.2f} mm"
    x=[f'{i:.3f} → {j:.3f}' for i,j in zip(entry['old_mm'],entry['new_mm'])]
    k=' / '.join(f'{q:.1f}%'.replace('-','−') for q in entry['change_percent'])
    table1.append('| '+' | '.join([name,*x,k])+' |')
    values=[name]
    for key in ('peak_xyz_shift_mm','peak_rotation_deg'):
        a,b=[entry[tag][key]['value'] for tag in ['old_service','new_service']]
        values.append(f'{a:.3f} → {b:.3f}')
    table2.append('| '+' | '.join(values)+' |')
 p=D/'README.md';text=p.read_text()
 for table in [table1,table2]:
    start=text.find('| 左，1.40 mm',0 if table==table1 else text.index('另把原有'))
    end=text.index('\n\n',start)
    assert start>0
    text=text[:start]+'\n'.join(table)+text[end:]
 print(*table1,*table2,sep='\n')
 print('weakest generalized ratio',[(t['name'],t['worst_generalized_stiffness_ratio']) for t in rows if t['dx']==1.05])
 p.write_text(text)
if __name__=='__main__':run()
