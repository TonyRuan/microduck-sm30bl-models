"""Rebuild the hollow exterior from Pollen's meshes. Coordinates are the frame neutral pose in mm."""
import json
import numpy as np
from scipy.spatial import ConvexHull
from geometry import (ROOT, Solid, cone, cover, cube, mesh_body, original_points,
                      polygon_prism, post, skin_export, support_planes, support_solid)

OUTPUT = ROOT / "outputs" / "skin"
WALL = 2.4
HEAD_SHIFT = np.array([-23,0,0])


def affine(points, offsets, scale, center):
    return (points - center) * scale + offsets


def frame_access(shell, hull, x, y, seat, panel_top, top_flare):
    """M3 socket from above. A tubular column reacts panel loads at the frame seat."""
    column = post(x, y, seat, panel_top, 5.8)
    # A short flare spreads the local bending load into the crown without
    # adding a full-length conical mass to this lightweight service sleeve.
    flare = cone(x, y, panel_top - 9, panel_top + 2, 5.8, top_flare)
    column += flare ^ hull
    result = shell + column
    result -= post(x, y, seat - 1, panel_top + 10, 1.75)
    result -= post(x, y, seat + 5, panel_top + 10, 3.8)
    return result


def height_at(solid, x, y):
    # Ray intersections are used on this convex hull so sockets terminate
    # below the smooth exterior even when the roof is sloping.
    hits = solid.ray_cast((x, y, 1000), (x, y, -1000))
    return max(hit.position[2] for hit in hits)


def torso():
    points = np.vstack([original_points(k) for k in ("left_shell", "right_shell")])
    points = affine(points, [-84, 0, 355], [1.86, 1.66, 1.12], [-5, 0, 13])
    cap, hull = cover(points, WALL, 347)
    # Stay behind the neck region; a fully open front serves the cable path.
    cap = cap.trim_by_plane((-1, 0, 0), 24)
    for sign in (-1,1):
        cap -= cube((-70,42 if sign>0 else -80,0),(0,80 if sign>0 else -42,390))
    for y in (-38, 38):
        cap = frame_access(cap, hull, -137, y, 340, height_at(hull, -137,y) - 1.0, 11)
    return cap


def head():
    top = original_points("top_head_shell")
    bottom = original_points("bottom_head_shell")
    beak = original_points("soft_mouth_top")
    def place(p):
        return affine(p, [69, 0, 665], [1.24, 1.30, 1.02], [-24, -.1, 108])
    # Build a lower rim and forehead from one support envelope. Trimming
    # below the mouth servo produces the open underside for removal.
    cap, hull = cover(place(np.vstack([top, bottom, beak])), 1.6, 665)
    # Opening at the camera position in the official face. Circular through
    # the front wall only; the rear remains a continuous support surface.
    eye = place(original_points("eye"))
    ey = eye.mean(axis=0)
    window = Solid.cylinder(45, 14, 14, 72).rotate((0,90,0)).translate((ey[0] - 14, 0, ey[2]))
    cap -= window
    for y in (-18,18):
        cap = frame_access(cap, hull, 85, y, 642, height_at(hull,85,y)-1, 11)
    # Fixed upper bill. Its rear rail joins both cheeks across the lower
    # front opening, creating a smooth contact opposite the moving beak.
    lip = affine(beak, [196,0,666.5], [1.24,1.22,1.0], [69,-.1,108])
    # Offset pad is a 2.8 mm low-profile plate copied from the bill planform.
    contour = lip[:, :2][ConvexHull(lip[:,:2]).vertices]
    bill = polygon_prism(contour, 666.5,669.3)
    return (cap + bill).translate(HEAD_SHIFT)


def pedal(side):
    yc = 60 if side == "left" else -60
    src = original_points(f"sole_{side}__insert_molding")
    y0 = 50.42 if side=="left" else -50.42
    p = affine(src[:,:2], [0,yc], [2.35,1.74], [-30.53,y0])
    outline = p[ConvexHull(p).vertices]
    middle = outline.mean(0)
    contact = (outline-middle) * [.87,.93] + middle
    # Flat contact area with tapered rim, stiffened by longitudinal ribs.
    layers = [(contact, 0), (outline, 2.4), (outline, 3.8)]
    base = Solid.hull_points(np.vstack([np.column_stack((c,np.full(len(c),z))) for c,z in layers]))
    plate = cube((-11,yc-11,2.8),(11,yc+11,17))
    out = base + plate
    for sign in (-1,1):
        for x in (-41,53):
            rib = Solid.batch_hull([cube((min(x,x+.01),yc+sign*6-1.45,2),(x+1,yc+sign*6+1.45,4.4)),
                                    cube((-9,yc+sign*6-1.45,2),(9,yc+sign*6+1.45,15.5))])
            out += rib
    for x in (-6,6):
        for y in (yc-6,yc+6):
            # M3x5.7 brass insert, nominal OD 4.6, installed from frame face.
            out -= post(x,y,10.2,18,2.0)
            out -= cone(x,y,16.4,17.1,2.0,2.4)
    return out


def jaw():
    cloud = original_points("jaw_soft")
    p = affine(cloud, [199.5,0,626], [1.29,1.07,.88], [69,-.1,104])
    normals = support_planes(p)
    shell = support_solid(normals) - support_solid(normals,2.0)
    # Open tray above a low lip. This avoids trapping supports inside.
    shell = shell.trim_by_plane((0,0,-1), -626.5)
    # Place the upper tray edge 1.2 mm under the adjacent head rim at -5 degrees.
    # Transform that closed pose back into the registered zero configuration.
    hinge = np.array([147,0,639])
    shell = shell.translate((0,0,37.3)).translate(-hinge).rotate((0,5,0)).translate(hinge)
    flange = cube((176,-10,629),(184.2,10,649))
    for y in (-6, 6):
        bridge = Solid.batch_hull([cube((177,y-2,633),(181,y+2,648)),
                                   cube((190,y-2,656.5),(195,y+2,658.6))])
        shell += bridge
    shell += flange
    for z in (633,645):
        for y in (-6,6):
            bit = Solid.cylinder(6.9,2.0,2.0,36).rotate((0,90,0)).translate((175.9,y,z))
            lead = Solid.cylinder(.75,2.4,2.0,36).rotate((0,90,0)).translate((175.9,y,z))
            shell -= bit + lead
    return shell.translate(HEAD_SHIFT)


if __name__ == "__main__":
    info = []
    for name, make, body in (("torso",torso,"trunk_base"),("head",head,"bottom_head_shell"),
                             ("beak",jaw,"jaw"),("left_foot",lambda:pedal("left"),"ankle_left"),
                             ("right_foot",lambda:pedal("right"),"ankle_right")):
        model = make()
        result = skin_export(model,name,OUTPUT)
        result.update(body=body, center_mass_mm=np.round(mesh_body(model).center_mass,2).tolist())
        info.append(result)
        print(result,flush=True)
    (OUTPUT/"parts.json").write_text(json.dumps(info,indent=2)+"\n")
