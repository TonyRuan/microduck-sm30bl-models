from extract import *
from scipy.spatial import cKDTree
k='trunk'
def ranking():
    t=.32
    q=tm.load(D/'trials/trunk_32/cad.stl')
    dx=1.59;p=prepare(q,dx,k);n=len(p['cells'])
    c,e=FE(p).response(np.ones(n))
    print('e',e.sum(0)/c)
    for a,poly in windows(k,t):
        l=poly.exterior
        s=shp.get_coordinates(shp.segmentize(l,.51))
        tree=cKDTree(s);d=tree.query(p['cells'][:,[i for i in range(3) if i!=a]])[0]
        ok=(d<2.3)
        if a==0:ok&=p['cells'][:,0]<-20
        r=e[ok]/c
        print(int(a),list(map(round,poly.bounds)),int(ok.sum()),(1.e5*r.mean(0)).round(2))
if __name__=='__main__':ranking()
# One finite-element re-ranking after binary extraction. Retain the SIMP
# contours, moving the most My-sensitive and Fx-sensitive boundary inward.
sets={
90:[.54,.54,.10,.44,.38,.40,.42,.38],
91:[.49,.49,.14,.44,.38,.38,.41,.36],
92:[.43,.43,.14,.44,.34,.38,.40,.33],
93:[.48,.48,.21,.44,.33,.38,.41,.32],
94:[.49,.49,.09,.44,.34,.38,.41,.36],
}
if __name__=='__main__':
 for tag,levels in sets.items():
    try:emit(k,.32,levels=levels,tag=tag)
    except AssertionError as e:print(tag,'small ligament',e)
