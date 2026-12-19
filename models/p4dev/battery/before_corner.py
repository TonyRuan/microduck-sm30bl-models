from build import *
def get2():
 a=(-57.3333,211.55556);b=(-36.5333,176.08889)
 # Seat flange retains P3 external mating faces and M3 pilot clearance.
 earorient=rail([[a,b]],6.8,37.39,40.88888)
 ear=(solid('rear_tray')^mirror(earorient))
 # New direct transverse load webs into side shoulders. Nut and bolt access retained.
 paths=[[(-55,202),(-47,189),(-45,180)],[(-55,202),(-58.5,189),(-52,177),(-45,180)]]
 tr=rail(paths,2.75,23.1,38.0)
 # Shoulder truss and rounded protection.
 section=[[(-45,129),(-45,211),(-82,211),(-82,129),(-45,129)],[(-45,129),(-62,161),(-82,191),(-61,211)],[(-45,175),(-82,150)],[(-45,194),(-82,183)],[(-82,129),(-103,129),(-108,140),(-112,155),(-112,185),(-108,201),(-103,211),(-82,211)],[(-82,129),(-112,155),(-82,180),(-108,201)]]
 left=rail(section,2.75,22.9,25.5)
 # Brake friction points should remain behind controller.
 front=box(-44.5,-41.9,-24.8,24.8,126.5,213.5)
 for y in [-14.,14.]:
  front-=box(-45,-41,y-5.85,y+5.85,125.,215.)
 # slots are carried across the outer surface, the opening passes the cable and connector.
 shelf=box(-105.25,-42,-24.8,24.8,126.35,129.)
 shelf-=box(-99,-48,-9.4,9.4,125,131)
 for y in (-14,14):
  shelf-=box(-102,-46,y-5.5,y+5.5,125.0,126.85)
 core=mirror(left+tr)+front+shelf+shelf.mirror([0,0,1]).translate([0,0,340])
 core-=box(-120,-44.5,-22.89,22.89,129,211)
 frame=core+ear
 return {'rear_tray':frame,'battery':box(-85.5,-45.5,-21.5,21.5,130.5,209.5),'controller':box(-106.5,-88.5,-21,21,132.5,207.5)}
if __name__=='__main__':export(get2())
