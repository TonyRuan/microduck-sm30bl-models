from build import *
import build
def extra(sign=1):
 # Straight relief at 50 degrees trims the sharp tip closest to the hip saddle.
 plane=md.Manifold.cube((20.,13.,10.)).translate((-28.,76.0,120.66)).transform(np.column_stack((R.T,-R.T@t)))
 return cut(sign)+plane.scale((1,sign,1))
build.cut=extra
build.build(D/'alt',[])
