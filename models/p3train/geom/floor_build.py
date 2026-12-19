from cadcheck import *
def build():
 g=Guard()
 root=ET.Element('asset');record={}
 for j,name in enumerate(['torso']+[n+'_link'for n in g.joints]):
  v=np.vstack([g.surf[i]for i,k in enumerate(g.names)if g.node[i]==j and k not in ['left_foot','right_foot']])
  off=g.origin if not j else g.anchors[j-1]
  v=np.unique(np.round(v-off,6),axis=0)
  h=ConvexHull(v);x=v[h.vertices]
  ET.SubElement(root,'mesh',name='floor_'+name,scale='.001 .001 .001',vertex=' '.join('%.6f'%r for r in x.ravel()))
  record[name]=dict(vertices=len(x),bounds_mm=[x.min(0),x.max(0)])
 ET.indent(root);ET.ElementTree(root).write(D/'floor_meshes.xml',encoding='utf-8',xml_declaration=True)
 dump(D/'floor_meshes.json',dict(cad=g.sig,bodies=record))
if __name__=='__main__':build()
