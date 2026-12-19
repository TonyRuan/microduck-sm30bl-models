from morph import *
def trunk(xml,parts):
 g=read(D.parent/'structure/final/summary.json')['parts']
 for u in parts:
  if u['key']in g:
   v=g[u['key']]
   for key in ['mass_g','com_cad_mm','unit_inertia_m2']:u[key]=v[key]
if __name__=='__main__':
 m=build(D/'near.xml',overrides=trunk)
 print('mass',m.body_mass.sum())
