from common import *
sys.path.insert(0,str(FIT/'checks'))
from motion import Bench,plan
def run(step=.1):
 st=Bench()
 for name in ['left_yaw_roll','right_yaw_roll']:
    st.replace(st.names.index(name),solid(trimesh.load_mesh(D/(name+'.stl'))))
 records=[]
 for row in plan():
    seq=row['seq']
    if seq in (17,18,26,27,30,31,34):
        result=st.test(row,step);records.append(result);print(seq,result['peak_mm3'],result['collisions'],flush=True)
    st.ready.add(seq)
 out('bench.json',records)
if __name__=='__main__':run()
