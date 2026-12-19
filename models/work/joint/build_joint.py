"""SM30BL joint module. All dimensions in mm, purchased motor rear face Z=0."""
import json
import math
from pathlib import Path
import sys

import cadquery as cq

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "outputs/joint"
sys.path.insert(0, str(ROOT / "work/servo"))
from build_reference import installed_horn, servo_body


def box(x1, x2, y1, y2, z1, z2):
    return cq.Solid.makeBox(x2-x1, y2-y1, z2-z1, (x1, y1, z1))


def cylinder(radius, start, length, direction=(0, 0, 1)):
    return cq.Solid.makeCylinder(radius, length, start, direction)


def zhole(x, y, radius, bottom, top):
    return cylinder(radius, (x, y, bottom), top-bottom)


def port_drills(y1, y2):
    return [cylinder(1.7, (x, y1, z), y2-y1, (0, 1, 0))
            for x in (-6, 6) for z in (14, 26)]


def fixed_frame():
    # Both half-columns clear the housing sides. The cross bridge only crosses
    # the rear cover at Y=0, away from the two rearward-facing cable sockets.
    cells = [box(-19.7, 19.7, -38.1, -30.7, 24.05, 29.05),
             box(-19.7, 19.7, 10.7, 17.8, 24.05, 29.05),
             box(-19.7, 19.7, -3.8, 3.8, -6.2, -0.6),
             zhole(0, 0, 10.75, -6.2, -0.6)]
    for side in (-1, 1):
        low, high = sorted((side*14.7, side*19.7))
        cells += [box(low, high, -38.1, 17.8, 24.05, 29.05),
                  box(low, high, -3.8, 3.8, -6.2, 29.05)]
    cuts = [zhole(x, -34.2, 1.65, 23, 30) for x in (-16.4,16.4)]
    cuts += [cylinder(3.25,(x,-39,26),2.0,(0,1,0)) for x in (-6,6)]
    cuts += [zhole(x, y, 1.65, 22.5, 31)
             for x in (-4.9, 4.9) for y in (-34.2, 14.2)]
    # Rear insertion. 625 outer ring registers on the internal shoulder.
    cuts += [zhole(x,0,1.025,-6.3,-0.6) for x in (-12.8,12.8)]
    cuts += [zhole(0, 0, 8.05, -7, -1.0), zhole(0, 0, 6.4, -1.1, .5)]
    # Keep the two front corners outside the sweeping clevis face.
    allow = box(-22,22,-45,.2,-8,32).fuse(zhole(0,0,21.55,-8,32))
    return cells[0].fuse(*cells[1:]).intersect(allow).cut(*cuts).clean()


def fixed_port():
    # Detach the end plate to drive the four link screws in free space.
    cells = [box(-11,11,-43,-39,8.5,31.5),
             box(-19.7,19.7,-43,-39,29.05,33.55)]
    for sign in (-1,1):
        ledge = [(12.6,-43),(19.7,-43),(19.7,-30.8),(14.7,-30.8),
                 (14.7,-31.5),(12.6,-33.65)]
        cells.append(cq.Workplane("XY").workplane(offset=29.05).polyline(
            [(sign*x,y) for x,y in ledge]).close().extrude(4.5).val())
    cuts = port_drills(-44,-38.8)
    cuts += [zhole(x,-34.2,1.65,28.9,34) for x in (-16.4,16.4)]
    return cells[0].fuse(*cells[1:]).cut(*cuts).clean()


def moving_spine():
    # Bearing pin is installed from above this plate before mating the yoke.
    cells = [zhole(0, 0, 11.75, -14.1, -8.55),
             box(-9.5, 9.5, 0, 29, -14.1, -8.55),
             box(-11.2, 11.2, 24.3, 29, -14.1, 46.9),
             box(-11.2, 11.2, 20, 29, 39.4, 46.9)]
    result = cells[0].fuse(*cells[1:]).cut(
        zhole(0, 0, 9.62, -11.55, -8.2), *port_drills(24, 30))
    # Flush inner faces let the fork sweep past the stationary cradle.
    for x in (-6,6):
        for z in (14,26):
            result = result.cut(cq.Solid.makeCone(3.15,1.7,1.45,(x,24.3,z),(0,1,0)))
    for x in (-6.5, 6.5):
        # DIN 7991 M3x5, head diameter 6.0, flat head from rear.
        result = result.cut(zhole(x, 0, 1.65, -14.3, -11.3),
                            cq.Solid.makeCone(3.15, 1.65, 1.5, (x, 0, -14.1)))
    for x in (-6, 6):
        result = result.cut(zhole(x, 24.5, 2.00, 40.4, 47.1))
    return result.clean()


def drive_arm():
    cells = [zhole(0, 0, 12.4, 46.9, 51.4),
             box(-9.5, 9.5, 0, 29, 46.9, 51.4),
             box(-11.2, 11.2, 20, 29, 46.9, 51.4)]
    result = cells[0].fuse(*cells[1:])
    holes = [(8.25,0),(-8.25,0),(0,8.25),(0,-8.25)]
    # Recess screw heads by 1 mm: M3x6 then engages 2.5 mm of tapped horn.
    for x, y in holes:
        result = result.cut(zhole(x, y, 1.65, 46, 52),
                            zhole(x, y, 3.15, 50.4, 52))
    for x in (-6, 6):
        result = result.cut(zhole(x, 24.5, 1.65, 46, 52))
    return result.cut(zhole(0, 0, 3.6, 46, 52)).clean()


def steel_pin():
    # Manufacture as one turned part with tapped M3 holes after turning.
    # Thread major diameter in CAD. Actual shop taps 2.5 mm pilot then M3.
    result = zhole(0, 0, 9.5, -11.55, -8.55).fuse(zhole(0, 0, 2.496, -8.55, -1.12))
    return result.cut(*(zhole(x, 0, 1.5, -12, -8.4) for x in (-6.5, 6.5))).clean()


def bearing_retainer():
    # Screws clamp the ring to the stationary cradle; the bearing outer
    # race has 0.20 mm axial float between this ring and the front shoulder.
    obj = zhole(0,0,10.4,-7.8,-6.2).fuse(box(-16.0,16.0,-3.5,3.5,-7.8,-6.2))
    cuts=[zhole(0,0,6.4,-8,-6)]
    for x in (-12.8,12.8):
        cuts += [zhole(x,0,1.4,-8,-6),
                 cq.Solid.makeCone(2.6,1.4,1.2,(x,0,-7.8))]
    return obj.cut(*cuts).clean()


def bearing():
    return zhole(0,0,8,-6,-1).cut(zhole(0,0,2.5,-6.1,-0.9))


def fit_coupon():
    # Each hole is open from both sides so a test bearing can be pushed out.
    obj = box(0, 60, 0, 20, 0, 4)
    for x, dia in [(10,16.0),(30,16.1),(50,16.2)]:
        obj = obj.cut(zhole(x, 10, dia/2, -1, 5))
    # One, two, three physical index notches on the same long edge.
    for k, x in enumerate((10,30,50), 1):
        for j in range(k):
            obj = obj.cut(zhole(x+(j-(k-1)/2)*2.4, 0, 0.7, -1, 5))
    return obj.clean()


PARTS = {"J01_fixed_cradle": (fixed_frame, "fixed", (0.15,0.47,0.53)),
         "J02_moving_spine": (moving_spine, "moving", (0.92,0.53,0.16)),
         "J03_drive_arm": (drive_arm, "moving", (0.95,0.65,0.24)),
         "J04_steel_pin": (steel_pin, "moving", (0.68,0.72,0.77)),
         "J05_fixed_port": (fixed_port, "fixed", (0.18,0.52,0.57)),
         "J06_bearing_retainer": (bearing_retainer, "fixed", (0.23,0.49,0.55)),
         "REF_625_2RS": (bearing, "fixed", (0.42,0.46,0.49)),
         "REF_SM30BL": (servo_body, "fixed", (0.18,0.19,0.22)),
         "REF_factory_horn": (installed_horn, "moving", (0.75,0.77,0.81))}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    setting = {"mm": True, "pivot": [0, 0, 20], "parts": {}}
    assembly = cq.Assembly(name="SM30BL_joint")
    for name, (builder, group, color) in PARTS.items():
        solid = builder()
        assert solid.isValid() and len(solid.Solids()) == 1, name
        cq.exporters.export(solid, str(OUT/(name+".step")))
        cq.exporters.export(solid, str(OUT/(name+".stl")), tolerance=.045, angularTolerance=.10)
        assembly.add(solid, name=name, color=cq.Color(*color))
        setting["parts"][name] = dict(group=group, color=color, volume_mm3=round(solid.Volume(),2))
    assembly.export(str(OUT/"joint_assembly.step"))
    cq.exporters.export(fit_coupon(), str(OUT/"FIT_bearing_coupon.stl"), tolerance=.03, angularTolerance=.08)
    (OUT/"joint_parts.json").write_text(json.dumps(setting, indent=2)+"\n")


if __name__ == "__main__":
    main()
