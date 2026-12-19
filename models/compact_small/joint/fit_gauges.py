"""Two physical datum gauges. Use only unpowered to inspect a sample SM30BL."""
from build import OUT,box,dz
import cadquery as cq

def main():
    out=OUT/'fit'
    out.mkdir(exist_ok=True)
    # Gauge only needs to establish the four centers against the ear seats; the
    # 0.75-mm radial relief admits ordinary printed-corner errors.
    pieces=[box(-17.8,17.8,-37.8,-30.75,0,2.5),
            box(-17.8,17.8,10.75,17.8,0,2.5)]
    for x in [-16.15,16.15]:
        pieces.append(box(x-1.65,x+1.65,-37.8,17.8,0,2.5))
    ears=pieces[0].fuse(*pieces[1:]).cut(*[dz(1.75,-.1,2.6,x,y)
        for x in [-4.9,4.9] for y in [-34.2,14.2]]).clean()
    disk=dz(11.8,0,2).cut(dz(3.45,-.1,2.1),
            *[dz(1.65,-.1,2.1,x,y) for x,y in [(8.25,0),(-8.25,0),(0,8.25),(0,-8.25)]])
    for name,part in [('G1_ear_spacing',ears),('G2_horn_PCD',disk)]:
        cq.exporters.export(part,str(out/f'{name}.stl'),tolerance=.035,angularTolerance=.10)
if __name__=='__main__':main()
