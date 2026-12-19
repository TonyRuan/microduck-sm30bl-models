"""Audit P6G's five non-installed gauge STLs. Never modify the input package."""
from optimize import *
base=old.parent/'P6G_FDM'
def audit():
 out={}
 for f in sorted(base.rglob('gauges/*.stl')):
  name=f.stem;m=tm.load(f)
  assert m.is_volume and m.body_count==1 and m.is_winding_consistent and m.is_watertight and m.bounds[0,2]==0
  o=solid(m)
  def holes(z):return sorted([Polygon(r) for r in o.slice(z).to_polygons()],key=lambda p:-p.area)[1:]
  def box(g):return np.subtract(g.bounds[2:],g.bounds[:2])
  def center(g):return np.asarray(g.centroid.coords[0])
  def eq(a,b):assert np.allclose(a,b,atol=.0076),(a,b)
  if name.startswith('mock'):
   power=name.startswith('mock_battery')
   typ='电池' if power else '电控'
   src='p4dev/battery/dummy.py'
   eq(m.extents,[40,43,79]if power else [18,42,75]);eq((m.extents[:2]-box(holes(4)[0]))*.5,[1.2,1.2])
   assert len(holes(.4))==power
   if power:eq(box(holes(.4)[0]),[19,14])
   yz=o.transform(np.eye(3,4)[[1,2,0]]).slice(.6).to_polygons()
   assert len(yz)==2
   eq(min(Polygon(q).area for q in yz),5.5**2)
   purpose=typ+'占位空样，1.2 mm 壁厚。顶部开口，侧壁菱形孔供抽取绳穿过。'+('底部 19 × 14 mm 窗口用于模拟出线。' if power else '底板无孔。')
   note='核对外形、装入与抽取，不计入装机质量，不能代替真实配重。'
  elif name=='FIT_coupon':
   src='compact_small/joint/print_parts.py';eq(m.extents,[82,18,7]);u=holes(.1);assert len(u)==5 and len(holes(.25))==6
   eq([box(q)[0]for q in sorted(u,key=lambda p:p.centroid.x)],[10,10.15,10.3,3.4,2.24])
   eq([box(q)[1]for q in sorted(holes(6.),key=lambda p:p.centroid.x)[3:]],[5.8,4.25,4.0])
   purpose='Ø10.00、10.15、10.30 轴承试孔，边缘缺口标序。M3/M2 六角槽和通孔试配，Ø4 盲孔试热熔嵌件。'
   note='按同材料、喷嘴与摆向校准，孔周保留原壁厚。'
  elif name=='G1_ear_spacing':
   src='compact_small/joint/fit_gauges.py';u=holes(1.0);assert len(u)==5
   eq(box(u[0]),[29,41.5]);eq([box(q)[0]for q in u[1:]],[3.5]*4);eq(np.ptp([center(q)for q in u[1:]],axis=0),[9.8,48.4])
   purpose='四个 Ø3.5 孔核对 SM30BL 耳孔中心距 9.8 × 48.4 mm，中窗 29 × 41.5 mm 避让机壳。'
   note='保持四孔的相对位置、量规平面和边框刚度。'
  else:
   assert name=='G2_horn_PCD'
   src='compact_small/joint/fit_gauges.py';u=holes(1.0);assert len(u)==5
   eq([box(q)[0]for q in u],[6.9]+[3.3]*4);eq([2*np.linalg.norm(center(q))for q in u[1:]],[16.5]*4)
   purpose='舵盘量规。中心 Ø6.9 孔让位，四个 Ø3.3 孔核对 Ø16.5 mm 节圆。'
   note='保留节圆、中心与端面，以实物舵盘试配。'
  out[f.relative_to(base).as_posix()]=dict(audit=purpose,note=note,decision='保留校准几何，不装机，不做减重优化',size_mm=m.extents.round(3),single_watertight=True,consistent_winding=True,solid_volume_mm3=round(m.volume,3),through_genus=(2-m.euler_number)//2,source=src,sha256=sha(f))
 assert len(out)==5
 put(here.parent/'accessories.json',out)
if __name__=='__main__':audit()
