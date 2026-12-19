from clearance import *
for c in ['prone','ff']:
 q=np.load(here/(c+'_static.npy'))
 z=g.audit(q);dump(here/(c+'_static_cad.json'),z)
 print(c,z['clashes'],list(z['hits'])[:5],z['min_ground_mm'])
