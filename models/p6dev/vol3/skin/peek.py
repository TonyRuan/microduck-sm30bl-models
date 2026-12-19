from show import *
def sec(o,z):
 p=sh.Polygon()
 for r in o.slice(z).to_polygons():
    if len(r)>2:p=p.symmetric_difference(sh.Polygon(r).buffer(0))
 return p
def peek(k,ts,bounds,levels):
 im=Image.new('RGB',(320*len(levels),240*len(ts)),'white');dr=ImageDraw.Draw(im)
 for i,t in enumerate(ts):
    s=solid(tm.load(D/'trials'/t/'print'/(k+'.stl')).apply_transform(np.linalg.inv(layout(k)[0])))
    for j,z in enumerate(levels):
        q=sec(s,z)
        if k=='lower_bill':q=sh.affinity.rotate(q,90,origin=(0,0))
        draw(im,q,15+j*320,i*240+8,295,205,fixed=bounds)
        dr.text((j*320+10,i*240+210),t+' / '+str(z),fill='black')
 im.save(D/(k+'_sections.png'))
if __name__=='__main__':
    peek('lower_bill',['11034','11044','11053'],[-74,58,74,139],[329.7,330.3,331.,332.])
    peek('face',['14046','14053','14061'],[-2,-2,142,71],[.2,1.45,2.0,2.6])
