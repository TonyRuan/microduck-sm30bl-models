from pick import *
from scipy.ndimage import gaussian_filter1d
def smooth(p):
 # Resample and smooth the solved void ring; strictly project to passive boundaries.
 u=p.exterior
 xy=s.get_coordinates(s.line_interpolate_point(u,np.arange(0,u.length,.10)))
 q=Polygon(gaussian_filter1d(xy,15.,axis=0,mode='wrap')).buffer(.15).intersection(domain.buffer(-.07))
 q=q.buffer(-1.95).buffer(1.92).simplify(.026)
 assert q.geom_type=='Polygon' and q.is_valid and not q.interiors
 return q
def output(th):
 cuts=[smooth(q) for q in contours(D/'web',th)]
 pic(cuts,D/'web'/f'final{th}.png')
 assert all(domain.covers(p) for p in cuts)
 print(th,len(cuts),sum(c.area for c in cuts),gap(cuts),score([])/score(cuts),flush=True)
 return cuts
if __name__=='__main__':
 for x in map(float,sys.argv[1:]):output(x)
