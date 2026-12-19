from pathlib import Path
import subprocess,ctypes as c,numpy as np
here=Path(__file__).resolve().parent
lib=here/'broad.so'
if __name__=='__main__':
 subprocess.check_call(['c++','-std=c++17','-shared','-fPIC','-O3',str(here/'broad.cpp'),'-o',str(lib)])
def attach(guard):
 if not lib.exists():return
 fn=c.CDLL(str(lib)).pairbox
 fn.restype=c.c_int;fn.argtypes=[c.c_int]+[c.c_void_p]*7
 n=guard.n;assert n<=1024
 node=np.ascontiguousarray(guard.node,dtype=np.int32)
 assert 0<=min(node)<=max(node)<16
 # Pair eligibility must be uniform over each unordered pair of links.
 for mask in [guard.far,guard.active]:
  assert mask.dtype==np.bool_ and mask.flags.c_contiguous
  for i in range(16):
   for j in range(i+1,16):
    sub=(mask|mask.T)[np.ix_(node==i,node==j)]
    assert sub.all() or not sub.any()
 out=np.empty((2,n*n),dtype=np.int32)
 addr=[a.ctypes.data for a in [node,guard.mid,guard.half]]
 assert all(a.dtype==np.float64 and a.flags.c_contiguous for a in [guard.mid,guard.half])
 def pairs(R,t,far=False,gap=0.):
  assert node.size==n and not gap and all(a.dtype==np.float64 and a.flags.c_contiguous for a in [R,t])
  k=fn(n,*addr,R.ctypes.data,t.ctypes.data,(guard.far if far else guard.active).ctypes.data,out.ctypes.data)
  return out[0,:k],out[1,:k]
 guard.pairs=pairs
