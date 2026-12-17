"""RTX 5090 FE dual-fan rack. CadQuery 2.8, millimeters. Run from any directory."""
from pathlib import Path
import argparse
import json
from functools import lru_cache
from math import cos, pi, sin
import cadquery as cq

ROOT = Path(__file__).resolve().parent
NOSE = 304.5
MOUNT_Y = (-21.75, 21.25)
MOUNT_Z = (-10.25, -10.25)
BACKPLATE = 0.0
DECK = 25.0
DECK_BOTTOM = 14.0
WIRE_TAB_EDGE_Y = -66.0
WIRE_TAB_THICKNESS = 3.0
REAR_WIRE_TAB_CENTERS = (115.0,)
FRONT_WIRE_TAB_CENTERS = (214.0, 312.0)
WIRE_TAB_SLOT_OFFSETS = (2.15, 6.15)
FRONT_FAN_X = 263.0
REAR_FAN_X = 66.0
FAN_HOLE_OFFSET = 30.0
GPU_EDGE_Y = 61.25
FAN_Y = -33.0
TRAY_EDGE_Y = 56.25
SPINE_Y = 38.5
SPINE_REAR = (123.5, 133.5)
SPINE_FRONT = (182.0, 193.0)
FRONT_BOLTS = ((317.0, -38.0), (317.0, 38.0))
TAPE_THICKNESS = 0.25
FAN_SCREW_CLEARANCE = 5.5
FAN_TOOL_RADIUS = 5.75
FAN_SLEEVE_RADIUS = 7.65
FAN_SEAT_Z = DECK - 2.5
CLIP_SHIFT_X = 125.5
CLIP_SCREW_XS = (148.5, 161.5)
CLIP_SCREW_Z = 10.0
CLIP_SHIFT_Y = 7.25
CLIP_TOE_TIP_Y = -55.75
CLIP_TENSION_XY = (155, -77.5 + CLIP_SHIFT_Y)
CLIP_TOP_Z = 16.8
CLIP_BRIDGE_BOTTOM = 18.0
GPU_BOTTOM_Z = -40.0
M3_PITCH = 0.50
M3_CLEARANCE = 0.30
M3_SIDE_DEPTH = 4.85
M3_TENSION_DEPTH = 6.7
M3_HEAD_POCKET_DIAMETER = 6.0
DUCT_SECTIONS = 128
REAR_VENTS = ((135,0,13,5),)
FRONT_VENTS = ((171,0,10,5),(181,0,23,5),(191,0,35,5))
REFERENCE_PROFILES = json.loads((ROOT / "reference_profiles.json").read_text(encoding="utf-8"))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def cylinder(radius, height, xyz, direction=(0, 0, 1)):
    return cq.Solid.makeCylinder(radius, height, cq.Vector(*xyz), cq.Vector(*direction))


@lru_cache(maxsize=8)
def m3_cutter(depth, clearance):
    """Right-hand M3 × 0.50 female thread with FDM diametric allowance."""
    minor = (2.459 + clearance) / 2
    major = (3.0 + clearance) / 2
    allowance = 0.06
    start = -M3_PITCH
    helix = cq.Wire.makeHelix(M3_PITCH, depth + 2 * M3_PITCH, minor,
                              center=(0, 0, start))
    groove = (cq.Workplane("XZ").polyline([
        (minor - allowance, start - 0.205),
        (major, start - 0.045),
        (major, start + 0.045),
        (minor - allowance, start + 0.205),
    ]).close().sweep(helix, isFrenet=True).val())
    limit = cylinder(major + .10, depth + .2, (0, 0, -.2))
    chamfer = cq.Solid.makeCone(major + .12, minor, .44, cq.Vector(0, 0, -.04))
    core = cylinder(minor, depth + .2, (0, 0, -.2))
    return core.fuse(groove.intersect(limit), chamfer).clean()


def m3_socket(depth, clearance, opening, rotation):
    cutter = m3_cutter(depth, clearance)
    return cutter.rotate((0, 0, 0), (1, 0, 0), rotation).translate(opening)


def prism(points, start_y, width):
    """Polygon in X/Z, extruded across the card in +Y."""
    vertices = [cq.Vector(x, start_y, z) for x, z in points]
    wire = cq.Wire.makePolygon(vertices, close=True)
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(0, width, 0))


def plate_hole(part, x, y, diameter, countersink=False):
    part = part.cut(cylinder(diameter / 2, 40, (x, y, -5)))
    if countersink:
        seat = DECK - (4.0 if x == 317 else 1.8)
        part = part.cut(cylinder(4.55, 6, (x,y,seat)),
                        cq.Solid.makeCone(4.3,2.2,2.1,cq.Vector(x,y,seat),cq.Vector(0,0,-1)))


    return part


def fan_holes(center):
    return [(center + dx, FAN_Y + y) for dx in (-FAN_HOLE_OFFSET, FAN_HOLE_OFFSET)
            for y in (-FAN_HOLE_OFFSET, FAN_HOLE_OFFSET)]


def fan_tool_path(x, y):
    """An underside counterbore leaves a 2.5 mm mounting land at the fan."""
    return cylinder(FAN_TOOL_RADIUS, FAN_SEAT_Z + 5, (x, y, -5))


def cut_fan_recess(part, x, y, lower_face):
    shaft = cylinder(FAN_SCREW_CLEARANCE / 2, 3.7, (x, y, FAN_SEAT_Z - 0.2))
    lead_in = cq.Solid.makeCone(FAN_TOOL_RADIUS + 0.6, FAN_TOOL_RADIUS, 0.8,
                                cq.Vector(x, y, lower_face))
    return part.cut(fan_tool_path(x, y), shaft, lead_in)


@lru_cache(maxsize=8)
def fan_sleeve_positions(center, front, tape):
    wall = duct_wall(center, front, tape)
    sleeves = []
    for x, y in fan_holes(center):
        crossing = wall.intersect(fan_tool_path(x, y))
        if crossing.Volume() > 0.01:
            z0 = max(tape + 0.75, crossing.BoundingBox().zmin - 0.8)
            sleeves.append((x, y, z0))
    return tuple(sleeves)


def rim_ray(origin, dx, dy, contour):
    for (x, y), (next_x, next_y) in zip(contour, (*contour[1:], contour[0])):
        ex, ey = next_x - x, next_y - y
        cross = dx * ey - dy * ex
        if abs(cross) < 1e-9:
            continue
        distance = ((x - origin) * ey - y * ex) / cross
        fraction = ((x - origin) * dy - y * dx) / cross
        if distance > 0 and -1e-8 <= fraction <= 1 + 1e-8:
            return distance
    raise ValueError("Fan center must be within its duct perimeter.")


def duct_wire(center, front, z, radial_wall, at_fan=False, extra=0):
    key = "front" if front else "rear"
    contour = REFERENCE_PROFILES[key + ("_inner" if radial_wall else "_outer")]
    points = []
    angular_step = 2 * pi / DUCT_SECTIONS
    angles = [index * angular_step for index in range(DUCT_SECTIONS)]
    if front:
        # The rounded inner tip is far from the front fan center. Resolve its curvature.
        angles.extend(pi + (index + 0.5) * angular_step for index in range(-5, 5))
        angles.sort()
    for angle in angles:
        dx, dy = cos(angle), sin(angle)
        radius = (60.0 - radial_wall if at_fan else rim_ray(center, dx, dy, contour))
        # Reinforce shallow sloping walls above the 1 mm scanned contact ring.
        if radial_wall and not at_fan and z>0:
            radius -= max(0,abs(radius-60)-10)*0.085
        radius += extra
        points.append(cq.Vector(center + radius * dx, radius * dy + (FAN_Y if at_fan else 0), z))
    return cq.Wire.makePolygon(points, close=True)


def duct_envelope(center, front, tape, top=DECK_BOTTOM + 0.6, wall=0, extra=0):
    bottom = duct_wire(center, front, tape, wall, extra=extra)
    upper = duct_wire(center, front, top, wall, at_fan=True, extra=extra)
    return cq.Solid.makeLoft([bottom, upper], ruled=True)


def duct_wall(center, front, tape):
    body = duct_envelope(center, front, tape).cut(duct_envelope(center, front, tape, wall=3.4))
    return body


def tape_profile(center, front, height, tape):
    outer = duct_wire(center, front, 0, 0)
    inner = duct_wire(center, front, 0, 4.5)
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(outer, [inner]),
                                  cq.Vector(0, 0, height)).cut(box(128,201,-80,80,-1,3)).fuse(box(center-61, center+61, 53, 57,0,height)).cut(box(-5,330,TRAY_EDGE_Y,90,-1,3)).clean()


def air_vent(x, y, length, width, z0, z1):
    """An elongated opening with semicircular ends."""
    return (cq.Workplane("XY", origin=(x, y, z0))
            .slot2D(length, width, 90).extrude(z1 - z0).val())


def wire_tie_tab(center_x):
    """Power-side tab with two rounded through-slots for a zip tie."""
    edge = WIRE_TAB_EDGE_Y
    outline = [
        (-6, 1), (-6, -6), (-4, -8.35),
        (4, -8.35), (6, -6), (6, 1),
    ]
    tab = (cq.Workplane("XY", origin=(center_x, edge, DECK - WIRE_TAB_THICKNESS))
           .polyline(outline).close().extrude(WIRE_TAB_THICKNESS).val())
    for offset in WIRE_TAB_SLOT_OFFSETS:
        slot = (cq.Workplane("XY", origin=(center_x, edge - offset, DECK - WIRE_TAB_THICKNESS - .1))
                .rect(4, 2).extrude(WIRE_TAB_THICKNESS + .2)
                .edges("|Z").fillet(.25).val())
        tab = tab.cut(slot)
    return tab



def tray(x):
    b=box(x-37,x+37,-70,4,14,25)
    if x==66:
        b=b.fuse(box(100,139,-51,-5,14,25))
        joints=[(121,-40),(121,-16)]
    else:
        b=b.fuse(box(175,229,-51,-5,14,25),box(296,324,-51,1,14,25))
        joints=[(196,-40),(196,-16),(317,-40),(317,-9)]
    b=b.cut(cylinder(33,14,(x,-33,13)))

    for a,y in joints:b=plate_hole(b,a,y,4.5,True)
    for a in ([37,95] if x==66 else [234,292]):
        # Narrow integral tie slots on bottom edge extensions alongside the frame.
        u=a-12 if a<x else a+12
        b=b.fuse(box(u-7,u+7,-70,-54,21,25))
        for y in [-66,-59]:b=b.cut(box(u-2,u+2,y-1,y+1,13,26))
    for a,y in fan_holes(x): b=cut_fan_recess(b,a,y,14)
    return b.clean()

def spine(tape,m3_clearance):
    beam=box(110,207,-49,-7,9.5,14).fuse(box(139,175,-49,-7,13,20))
    crossbar=box(147,163,-65,-40,7,20)
    # Seat the crossbar over the flat center cover, inboard of its rounded edge.
    foot = box(147, 163, -52, -43, tape, 7.4)
    outer_mount = box(17, 42, -74, -68.5, 6, 17).fuse(
        box(16, 43, -74, -60, 12, 14),
        box(25.5, 33.5, -74, -68.1, 15, 20.0),
        box(25.5, 33.5, -81.5, -68.1, CLIP_BRIDGE_BOTTOM, 20.0),
    ).translate((CLIP_SHIFT_X, CLIP_SHIFT_Y, 0))
    beam = beam.fuse(crossbar, outer_mount, foot)
    for x in CLIP_SCREW_XS:
        beam = beam.cut(m3_socket(M3_SIDE_DEPTH, m3_clearance,
                                  (x, -74 + CLIP_SHIFT_Y, CLIP_SCREW_Z), -90))
    beam = beam.cut(cylinder(1.75, 20.0 - CLIP_BRIDGE_BOTTOM + .2,
                            (*CLIP_TENSION_XY, CLIP_BRIDGE_BOTTOM - .1)))

    for x in [121,196]:
        for y in [-40,-16]:beam=plate_hole(beam,x,y,4.5)
    return beam.clean()

def fan_access_fit_gauge(tape):
    """Replicate the deepest recess and seating land for a one-screw test."""
    body = cylinder(FAN_SLEEVE_RADIUS + 0.6, DECK - tape, (0, 0, tape))
    return cut_fan_recess(body, 0, 0, tape).clean()


def km(pt,direction,r=2.6,bore=1.75):
    return cq.Solid.makeCone(r,bore-.05,r-bore+.05,cq.Vector(*pt),cq.Vector(*direction))

def clip_slot(x, radius, y, depth):
    """Vertical closed slot, with an additional pocket for the screw head."""
    bottom, top = CLIP_SCREW_Z - 2, CLIP_SCREW_Z + 2
    return box(x - radius, x + radius, y, y + depth, bottom, top).fuse(
        cylinder(radius, depth, (x, y, bottom), (0, 1, 0)),
        cylinder(radius, depth, (x, y, top), (0, 1, 0)),
    )


def rear_hold_down_clip(m3_clearance, tape):
    toe_top = GPU_BOTTOM_Z - tape
    profile = [
        (-81, CLIP_TOP_Z), (-74, CLIP_TOP_Z), (-74, 5), (-73, 2), (-73, toe_top),
        (CLIP_TOE_TIP_Y, toe_top), (CLIP_TOE_TIP_Y, toe_top - 4),
        (-79.5, toe_top - 4), (-81, toe_top - 1.3),
    ]
    wire = cq.Wire.makePolygon([cq.Vector(17 + CLIP_SHIFT_X, y, z) for y, z in profile], close=True)
    clip = cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(25, 0, 0))
    for x in CLIP_SCREW_XS:
        clip = clip.cut(clip_slot(x, 1.75, -81.1, 7.2),
                        clip_slot(x, 3.4, -81.1, 3.1))





    clip = clip.translate((0, CLIP_SHIFT_Y, 0))
    socket = m3_socket(M3_TENSION_DEPTH, m3_clearance, (*CLIP_TENSION_XY, CLIP_TOP_Z), 180)
    window = cq.Workplane("XZ",origin=(155,-62,-19)).slot2D(31,12,90).extrude(16).val()
    return clip.cut(socket,window).clean()


def m3_thread_fit_gauge(clearance):
    """Check a side-printed thread using the intended pan head screw."""
    block = box(0,15,-4,6,0,10)
    return block.cut(cylinder(1.75,4.2,(7.5,-4.1,5),(0,1,0)),m3_socket(M3_SIDE_DEPTH,clearance,(7.5,0,5),-90)).clean()





def nose():
    b=box(NOSE,310.5,-49,28,-19,-3).fuse(box(NOSE,310.5,-49,1,-5,14),box(NOSE,324,-49,1,6,14))
    for y in MOUNT_Y:
        b=b.cut(cylinder(1.7,8,(NOSE-1,y,-10.25),(1,0,0)),cylinder(3.6,1,(310,y,-10.25),(1,0,0)))
    for y in [-40,-9]:b=plate_hole(b,317,y,4.5)
    return b.clean()

def bed_orientation(name, part):
    if "tray" in name or name in ("inboard_spine", "fan_access_fit_gauge"):
        part = part.rotate((0, 0, 0), (1, 0, 0), 180)
    if name in ("front_retention_adapter", "rear_hold_down_clip"):
        part = part.rotate((0, 0, 0), (0, 1, 0), -90)
    if name == "front_fit_gauge":
        part = part.rotate((0, 0, 0), (0, 1, 0), 90)
    bounds = part.BoundingBox()
    return part.translate((-bounds.xmin, -bounds.ymin, -bounds.zmin))


if __name__=='__main__':
    import itertools,trimesh as tr
    root=ROOT.parent
    parts=dict(rear_fan_tray=tray(66),front_fan_tray=tray(263),inboard_spine=spine(.25,.30),front_retention_adapter=nose(),rear_hold_down_clip=rear_hold_down_clip(.30,.25))
    asm=cq.Assembly()
    for n,b in parts.items():
        print(n,b.isValid(),len(b.Solids()),b.BoundingBox().ymin,b.BoundingBox().ymax,flush=True)
        assert b.isValid() and len(b.Solids())==1
        asm.add(b,name=n)
        f=root/'Clean parts'/(n+'.stl')
        bed_orientation(n,b).exportStl(str(f),.05,.1)
        assert tr.load_mesh(f).is_volume
    for a,b in itertools.combinations(parts.values(),2):assert a.intersect(b).Volume()<.001
    for x in (66,263):
        for b in parts.values():
            assert box(x-35,x+35,-68,2,25,50).intersect(b).Volume()<.001
            for u,y in fan_holes(x):assert cylinder(5.65,24.49,(u,y,-2)).intersect(b).Volume()<.001
    for x,y in [(121,-40),(121,-16),(196,-40),(196,-16),(317,-40),(317,-9)]:
        for b in parts.values():assert cylinder(4.2,3.2,(x,y,(6 if x==317 else 9.5)-3.21)).intersect(b).Volume()<.001
    asm.export(str(root/'CAD/5090_FE_rack_assembly.step'))
    q=box(-35,35,-35,35,0,2.5).cut(cylinder(33,4,(0,0,-1)))
    for x,y in itertools.product([-30,30],repeat=2):q=q.cut(cylinder(2.75,4,(x,y,-1)))
    q.exportStl(str(root/'Fit tests/70mm_fan_pattern.stl'))


