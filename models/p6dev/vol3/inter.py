from place import *
g=setup({'head_L':parts()['head_L']})
def s(k,old=False):
 n,b,v,f=(g.old if old else g.raw)[g.names.index(k)]
 p=tr.Trimesh(v,f);x=md.Manifold(md.Mesh64(np.array(p.vertices,order='C'),np.array(p.faces,dtype='uint64',order='C')))
 print(k, p.bounds, x.volume())
 return x
a=s('head_L');b=s('mouth/REF_SM30BL_case')
print((a^b).bounding_box());print(tr.load(parts()['head_L']).bounds)
