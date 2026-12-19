from release import *
def cylinder(x,x2,y,z,r):
    return md.Manifold.cylinder(x2-x,r,r,144).rotate([0,90,0]).translate([x,y,z])
def refine(face):
    c=(-.16,380.70822)
    bore=cylinder(133.34,144.,*c,16.14)
    ring=cylinder(133.34,144.,*c,17.8)-cylinder(133.26,145,*c,17.45)
    lamp=cylinder(134.55,140.,-38.56,391.90822,7.396)
    return face-(bore+ring+lamp)
