"""Reconstruct mating datums from FEETECH SM-30BL-C001 A/2, mm.

This reference is for installing a purchased servo and horn. The origin is on
the rear housing plane, on the output axis. The shaft points toward +Z and +Y
points toward the closer mounting ear. The STEP files use installation position,
so loading both into an assembly without moving them mates the horn.
"""

from math import cos, radians, sin
from pathlib import Path

import cadquery as cq

OUTPUT = Path(__file__).resolve().parent


def sketch_at(z):
    return cq.Workplane("XY").workplane(offset=z)


def axial_round(x, y, z, radius, height):
    return sketch_at(z).center(x, y).circle(radius).extrude(height)


def hex_prism(z, height):
    across_flats = 4.75
    radius = across_flats / (2 * cos(radians(30)))
    corners = [
        (radius * cos(radians(a)), radius * sin(radians(a)))
        for a in (30, 90, 150, 210, 270, 330)
    ]
    return sketch_at(z).polyline(corners).close().extrude(height)


def servo_body():
    # The case and top pad retain square corners for conservative clearance.
    case = sketch_at(0).center(0, -10).rect(28, 40).extrude(37.8)
    pad = sketch_at(37.8).center(0, -10).rect(19, 38).extrude(1.5)
    shoulder = axial_round(0, 0, 39.3, 12.9 / 2, 0.8)
    shaft = hex_prism(40.1, 5.8)
    # Model the threaded recess at nominal thread major diameter; depth is a
    # reference only (fastener listed as M3x6, tap depth not dimensioned).
    shaft = shaft.cut(axial_round(0, 0, 40.1, 1.5, 5.8))

    # The drawing dimensions the ear tips and bores, not the side taper.
    # This slightly enlarged, square-ended contour retains the corner stock.
    outline = [
        (-14, 10), (-14, 11.2), (-11, 14.2), (-10, 17),
        (10, 17), (11, 14.2), (14, 11.2), (14, 10),
        (14, -30), (14, -31.2), (11, -34.2), (10, -37),
        (-10, -37), (-11, -34.2), (-14, -31.2), (-14, -30),
    ]
    ears = sketch_at(29.05).polyline(outline).close().extrude(3.8)
    for x in (-4.9, 4.9):
        for y in (-34.2, 14.2):
            ears = ears.cut(axial_round(x, y, 29.05, 1.75, 3.8))

    # Rear cover screws, recessed 5264-4P sockets and labels are suppressed.
    return case.union(ears).union(pad).union(shoulder).union(shaft).val()


def installed_horn():
    # The socket is 4.5 deep. It bottoms on the z=45.9 shaft end.
    hub = axial_round(0, 0, 41.4, 5.3, 3)
    disk = axial_round(0, 0, 44.4, 11.5, 2.5)
    horn = hub.union(disk)
    horn = horn.cut(hex_prism(41.4, 4.5))
    horn = horn.cut(axial_round(0, 0, 45.9, 1.6, 1.0))
    for x, y in [(8.25, 0), (-8.25, 0), (0, 8.25), (0, -8.25)]:
        # Nominal thread-major diameter clearance representation.
        horn = horn.cut(axial_round(x, y, 44.4, 1.5, 2.5))
    return horn.val()


if __name__ == "__main__":
    case, horn = servo_body(), installed_horn()
    for name, solid, overall in (
        ("SM30BL_body_reference", case, (28, 54, 45.9)),
        ("SM30BL_horn_installed", horn, (23, 23, 5.5)),
    ):
        box = solid.BoundingBox()
        assert solid.isValid() and len(solid.Solids()) == 1
        assert all(abs(a-b) < 1e-5 for a,b in zip((box.xlen, box.ylen, box.zlen), overall))
        cq.exporters.export(solid, str(OUTPUT / (name + ".step")))
        round_trip = cq.importers.importStep(str(OUTPUT / (name + ".step"))).val()
        assert abs(round_trip.Volume() - solid.Volume()) < 1e-5
        print(name, overall, round(solid.Volume(), 2), "mm3")
    assert case.intersect(horn).Volume() < 1e-6
