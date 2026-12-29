"""
Two-part bracket for the pump and reservoir in the Cooler Master Cosmos 2 case.

It fills the 160 x 410 mm opening beside the motherboard tray and holds an
Alphacool Eisbecher Aurora D5 250 mm by its two 120 mm fan strips. One side is
screwed to the back of the tray, through the old rivet holes. The free side is
steadied by two adjustable links to the radiator bracket's frame screws.

Both plates print flat on their backs without supports. Flanges at the seam are
bolted together with M3 x 16 screws and nuts.

Coordinates (mm), seen from the motherboard side (the front):
    X - away from the tray. X=0 is the tray's edge of the opening.
    Y - up.                 Y=0 is the bottom edge of the opening.
    Z - towards the front.  Z=0 is the back face of the tray.
"""

from math import cos, radians
from pathlib import Path

from build123d import (
    Align,
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Circle,
    Cylinder,
    Locations,
    Mode,
    Part,
    Plane,
    Polyline,
    Rectangle,
    RectangleRounded,
    RegularPolygon,
    SlotOverall,
    export_step,
    extrude,
    fillet,
    make_face,
    mirror,
)
from ocp_vscode import show

from cad_utils import export_3mf
from fan_bracket_cad.bracket import (
    Point,
    Segment,
    bridge_layer,
    draw_ribs,
    fan_hole_spacing,
    floor_clearance,
    insert_boss_height,
    insert_hole_dia,
    insert_hole_min_depth,
    insert_min_wall,
    lower_height,
    max_print_size,
    plate_thickness,
    radiator_size,
    rib_width,
    side_case_holes,
    standoff_height,
)
from fan_bracket_cad.bracket import make_upper as make_radiator_plate

OUTPUT_DIR = Path(__file__).resolve().parents[2] / "outputs"

# ---------------- CASE (measured) ----------------
opening_width = 160.0        # from the tray to the case's front panel
opening_height = 410.0       # from the case floor
rivet_x = -5.0
rivet_ys = (50.0, 160.0, 225.0, 305.0, 386.0)
edge_height = 5.0            # the tray's edge is folded towards the front
tray_sheet = 1.0             # ASSUMED

# ---------------- RADIATOR (on the front panel, see fan_bracket_cad) ----------------
radiator_bracket_bottom = 10.0   # measured, above the case floor
fan_thickness = 25.0         # ASSUMED
radiator_depth = plate_thickness + standoff_height + radiator_size[2] + fan_thickness
min_radiator_clearance = 2.5

# Heights of the frame screws beside the radiator, which hold the links
radiator_origin_y = radiator_bracket_bottom + lower_height - floor_clearance
frame_screw_ys = sorted({y + radiator_origin_y for _, y in side_case_holes})

# In front of the tray's back face; negative is behind it. The links reach further
# than they fit: the radiator bracket's tall ribs are in the way at most positions.
frame_screw_z = 18.0         # ASSUMED: measure this before printing the links

# ---------------- PUMP AND RESERVOIR ----------------
strip_spacing = 240.0        # measured, between the strips' slots
strip_travel = 25.0          # measured, length of the slots
strip_thickness = 1.5        # ASSUMED
pump_width = 77.0            # datasheet, also its depth
reservoir_height = 242.0     # datasheet
motor_height = 27.0          # datasheet, below the reservoir
motor_dia = 62.0             # ASSUMED
pump_gap = 2.0               # ASSUMED: plate side of the strips to the pump
pump_bottom = 25.0           # above the case floor: room for wiring
# The loop only drains if this is not above the radiator's lower port, which is at
# 55 mm (measured), or 95 mm once the radiator bracket is updated
pump_outlet_y = pump_bottom + 65.0   # measured from the lowest point of the pump

# As close to the tray as the strip screws allow, to clear the radiator's fans
pump_x = 58.0
reservoir_middle = pump_bottom + motor_height + reservoir_height / 2
strip_ys = (reservoir_middle - strip_spacing / 2, reservoir_middle + strip_spacing / 2)

# ---------------- PLATES ----------------
back_z = -5.0                # space behind the tray (measured)
panel_thickness = 3.0
panel_top = back_z + panel_thickness
plate_y = (5.0, opening_height - 5.0)
plate_right = 149.0          # clears the corner of the links
corner_radius = 3.0
seam_y = 192.0               # between two rivet holes

# Strip behind the tray, full thickness. M3 heat-set inserts are pressed in from
# the back, so the screws, fitted from the front, pull them further in.
tongue_left = -10.0
tongue_right = 3.0
tongue_y = (38.0, 398.0)

# Everything in front of the panel stays clear of the tray's folded edge
front_left = 4.0
boss_left = 2.0              # the strip mounts are cut off here
rib_top = 4.0
side_rib_xs = (front_left + rib_width / 2, 128.0)

# Strip mounts: M4 x 12 screws from the front, nuts in pockets at the back
strip_z = 6.0                # clears the tray's folded edge
strip_boss_dia = 12.0
m4_hole_dia = 4.4
m4_nut_width = 7.2           # across flats, 7.0 plus clearance
m4_nut_height = 3.2
m4_length = 12.0
m4_pocket_depth = 5.0

# Seam flanges
flange_thickness = 5.0       # each
flange_top = 5.5
flange_screw_xs = (14.0, 76.0, 139.0)
flange_screw_z = 1.5         # room for the heads and nuts above the panel
m3_hole_dia = 3.4

# Pass-through for the pump and LED cables, below the pump
cable_size = (60.0, 28.0)
cable_centre = (pump_x, 28.0)

# Slots for the links, on the flat edge beside the right-hand rib
link_slot_x = 139.0
link_slot_length = 40.0
link_slot_ys = (222.0, 299.0, 378.0)   # one for each frame screw

# ---------------- LINKS TO THE RADIATOR BRACKET ----------------
link_width = 22.0
link_thickness = 5.0
link_slot_width = 4.0        # these bridge when printed, so allow some sag
link_foot = 30.0             # along the pump plate
link_wall = 36.0             # along the radiator plate
link_slot_start = 12.0       # from the outside of the other leg
# Front panel to the insert bosses, which the wall rests on
radiator_bracket_depth = plate_thickness + insert_boss_height


def strip_holes(y: float) -> list[Point]:
    r = fan_hole_spacing / 2
    return [(pump_x - r, y), (pump_x + r, y)]


def make_plate(upper: bool) -> Part:
    """The half of the bracket above or below the seam."""
    y0, y1 = (seam_y, plate_y[1]) if upper else (plate_y[0], seam_y)
    ty0, ty1 = (seam_y, tongue_y[1]) if upper else (tongue_y[0], seam_y)
    inside = 1 if upper else -1             # from the seam into this half
    strip_y = strip_ys[upper]
    rivets = [(rivet_x, y) for y in rivet_ys if y0 < y < y1]
    left, right = side_rib_xs
    end_y = y1 - 4.0 if upper else y0 + 4.0
    ribs: list[Segment] = [
        ((left, y0 + 1.2), (left, y1 - 1.2)),
        ((right, y0 + 1.2), (right, y1 - 1.2)),
        ((left, end_y), (right, end_y)),
        ((left, strip_y), (right, strip_y)),
        # Clear of the seam screws, so a hex key can reach them
        ((left, seam_y + 37.0 * inside), (right, strip_y)),
        ((right, seam_y + 37.0 * inside), (left, strip_y)),
    ]
    if not upper:
        rim_y = cable_centre[1] + cable_size[1] / 2 + 4.0
        ribs.append(((left, rim_y), (right, rim_y)))

    back = Plane.XY.offset(back_z)
    with BuildPart() as bp:
        with BuildSketch(back) as sk:
            with Locations(((plate_right + 1.0) / 2, (y0 + y1) / 2)):
                Rectangle(plate_right - 1.0, y1 - y0)
            outer = sk.vertices().group_by(Axis.Y)[-1 if upper else 0]
            fillet(outer, radius=corner_radius)
        extrude(amount=panel_thickness)
        tongue_centre = ((tongue_left + tongue_right) / 2, (ty0 + ty1) / 2)
        with BuildSketch(back), Locations(tongue_centre):
            Rectangle(tongue_right - tongue_left, ty1 - ty0)
        extrude(amount=-back_z)

        with BuildSketch(back):
            draw_ribs(ribs)
        extrude(amount=rib_top - back_z)
        with BuildSketch(back), Locations(*strip_holes(strip_y)):
            Circle(strip_boss_dia / 2)
        extrude(amount=strip_z - back_z)
        with Locations((boss_left, strip_y, 0)):     # room for the folded edge
            Box(
                strip_boss_dia,
                strip_boss_dia,
                strip_z,
                align=(Align.MAX, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )
        flange_y = seam_y + inside * flange_thickness / 2
        flange_centre = ((front_left + plate_right) / 2, flange_y)
        with BuildSketch(back), Locations(flange_centre):
            Rectangle(plate_right - front_left, flange_thickness)
        extrude(amount=flange_top - back_z)

        # Tray inserts, link slots and cable pass-through
        with BuildSketch(back):
            with Locations(*rivets):
                Circle(insert_hole_dia / 2)
            if upper:
                with Locations(*[(link_slot_x, y) for y in link_slot_ys]):
                    SlotOverall(link_slot_length, m3_hole_dia, rotation=90)
            else:
                with Locations(cable_centre):
                    RectangleRounded(*cable_size, 6.0)
        extrude(amount=-back_z + flange_top, mode=Mode.SUBTRACT)

        # Strip screws. One printed layer closes each nut pocket, so it bridges
        # without supports; the screw breaks through it.
        with BuildSketch(back), Locations(*strip_holes(strip_y)):
            RegularPolygon(m4_nut_width / 2 / cos(radians(30)), 6)
        extrude(amount=m4_pocket_depth, mode=Mode.SUBTRACT)
        above = back.offset(m4_pocket_depth + bridge_layer)
        with BuildSketch(above), Locations(*strip_holes(strip_y)):
            Circle(m4_hole_dia / 2)
        extrude(amount=strip_z - back_z, mode=Mode.SUBTRACT)

        # Seam screws
        with Locations(*[(x, flange_y, flange_screw_z) for x in flange_screw_xs]):
            Cylinder(
                m3_hole_dia / 2,
                flange_thickness + 1.0,
                rotation=(90, 0, 0),
                mode=Mode.SUBTRACT,
            )
    return bp.part


def make_link() -> Part:
    """L-shaped link, lying on its side as printed, so no layer line crosses the
    corner. The foot (along X) goes on the back of the pump plate, the wall
    (along Y) on the radiator plate. With the slots in the pump plate, it
    adjusts in every direction. Turn it over to point the wall the other way.
    """
    t = link_thickness
    with BuildPart() as bp:
        with BuildSketch() as sk:
            with BuildLine():
                Polyline(
                    (0, 0), (link_foot, 0), (link_foot, t),
                    (t, t), (t, link_wall), (0, link_wall),
                    close=True,
                )
            make_face()
            corner = sk.vertices().sort_by_distance((t, t))[0]
            fillet(corner, radius=1.0)
        extrude(amount=link_width)
        # XZ faces -Y and YZ faces +X; both sketches have Z up
        foot = link_foot - 4.0 - link_slot_start
        foot_slot = (link_slot_start + foot / 2, link_width / 2)
        with BuildSketch(Plane.XZ), Locations(foot_slot):
            SlotOverall(foot, link_slot_width)
        extrude(amount=-t, mode=Mode.SUBTRACT)
        wall = link_wall - 4.0 - link_slot_start
        wall_slot = (link_slot_start + wall / 2, link_width / 2)
        with BuildSketch(Plane.YZ), Locations(wall_slot):
            SlotOverall(wall, link_slot_width)
        extrude(amount=t, mode=Mode.SUBTRACT)
    return bp.part


def place_link(link: Part, y: float, forward: bool) -> Part:
    """The link on the back of the pump plate, against the radiator bracket."""
    wall_x = opening_width - radiator_bracket_depth
    # Foot towards the tray, wall towards the front, width along Y
    placed = link.rotate(Axis.X, 90).rotate(Axis.Z, 180)
    offset = back_z - link_thickness
    if not forward:
        placed = mirror(placed, about=Plane.XY)
        offset = back_z
    return placed.translate((wall_x, y - link_width / 2, offset))


def place_radiator_plate() -> Part:
    """The upper radiator plate, on the front panel."""
    z = frame_screw_z - side_case_holes[0][0]
    panel = Plane(
        origin=(opening_width, radiator_origin_y, z),
        x_dir=(0, 0, 1),
        z_dir=(-1, 0, 0),
    )
    return make_radiator_plate().moved(panel.location)


def make_tray() -> Part:
    """The edge of the motherboard tray, with its rivet holes and folded edge."""
    low = (Align.MAX, Align.MIN, Align.MIN)
    with BuildPart() as bp:
        Box(40.0, opening_height, tray_sheet, align=low)
        with Locations((tray_sheet, 0, 0)):
            Box(tray_sheet, opening_height, edge_height, align=low)
        with Locations(*[(rivet_x, y, 0) for y in rivet_ys]):
            Cylinder(1.5, 10.0, mode=Mode.SUBTRACT)
    return bp.part


def make_pump() -> Part:
    """Envelope of the reservoir, the motor and the strips' outer ends."""
    middle = sum(strip_ys) / 2
    bottom = middle - reservoir_height / 2
    z = strip_z + pump_gap
    with BuildPart() as bp:
        with Locations((pump_x, middle, z)):
            Box(
                pump_width,
                reservoir_height,
                pump_width,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
        with Locations((pump_x, bottom - motor_height / 2, z + pump_width / 2)):
            Cylinder(motor_dia / 2, motor_height, rotation=(90, 0, 0))
        for y in strip_ys:
            with Locations((pump_x, y, strip_z)):
                Box(
                    fan_hole_spacing + 14.0,
                    strip_travel + 8.0,
                    pump_gap,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )
    return bp.part


def overlap_volume(a: Part, b: Part) -> float:
    clash = a & b
    return sum(solid.volume for solid in clash.solids()) if clash else 0.0


def validate(
    name: str, part: Part, openings: int, obstacles: dict[str, Part] | None = None
) -> None:
    """Measure a part and stop before export if it is wrong."""
    size = part.bounding_box().size
    found = len(part.faces().sort_by(Axis.Z)[0].inner_wires())
    print(
        f"{name}: {size.X:.1f} x {size.Y:.1f} x {size.Z:.1f} mm, "
        f"{part.volume / 1000:.0f} cm3, {found} openings"
    )
    if not part.is_valid or len(part.solids()) != 1:
        raise ValueError(f"{name}: not a single valid solid")
    if max(size.X, size.Y) > max_print_size:
        raise ValueError(f"{name}: does not fit the print bed")
    if found != openings:
        raise ValueError(f"{name}: expected {openings} openings, found {found}")
    for other, obstacle in (obstacles or {}).items():
        if overlap_volume(part, obstacle) > 0.01:
            raise ValueError(f"{name}: runs into the {other}")


def check_fasteners() -> None:
    if -back_z < insert_hole_min_depth:
        raise ValueError("tray insert holes are too shallow")
    if rivet_x - tongue_left - insert_hole_dia / 2 < insert_min_wall:
        raise ValueError("tray insert walls are too thin")
    clamped = strip_z - back_z - m4_pocket_depth + strip_thickness
    tip = m4_length - clamped - m4_nut_height
    print(f"Strip screws: {tip:.1f} mm past the nut")
    if tip < 0 or clamped + m4_pocket_depth - strip_thickness < 0:
        raise ValueError("strip screws are too short")
    if clamped + m4_nut_height + tip > strip_z - back_z + strip_thickness:
        raise ValueError("strip screws stick out at the back")


def check_radiator() -> None:
    clearance = opening_width - radiator_depth - (pump_x + pump_width / 2)
    print(f"Pump to radiator fans: {clearance:.1f} mm")
    if clearance < min_radiator_clearance:
        raise ValueError("the pump is too close to the radiator fans")
    reach = (link_slot_length - m3_hole_dia) / 2
    for y in frame_screw_ys:
        if min(abs(y - slot) for slot in link_slot_ys) > reach:
            raise ValueError(f"no link slot at the frame screw at Y={y:.0f}")
    foot_reach = opening_width - radiator_bracket_depth - link_slot_x
    if not (
        link_slot_start + link_slot_width / 2
        <= foot_reach
        <= link_foot - 4.0 - link_slot_width / 2
    ):
        raise ValueError("the link's foot slot misses the plate's slots")


def template(part: Part) -> Part:
    """The first millimetre of a plate, to check the holes against the case."""
    box = part.bounding_box()
    centre = box.center()
    with BuildPart() as bp, Locations((centre.X, centre.Y, box.min.Z)):
        Box(
            box.size.X,
            box.size.Y,
            1.0,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
    return Part((bp.part & part).wrapped)


def main() -> None:
    check_fasteners()
    check_radiator()
    lower, upper, link = make_plate(False), make_plate(True), make_link()
    tray, pump = make_tray(), make_pump()
    obstacles = {"tray": tray, "pump": pump}
    # rivet holes + 2 nut pockets + the cable pass-through or 3 link slots
    validate("lower", lower, 2 + 2 + 1, {**obstacles, "upper plate": upper})
    validate("upper", upper, 3 + 2 + 3, obstacles)
    # One link just above the seam, to steady both plates, and one at the top
    link_ys = (frame_screw_ys[0], frame_screw_ys[-1])
    links = [place_link(link, y, forward=True) for y in link_ys]
    for placed in links + [place_link(link, y, forward=False) for y in link_ys]:
        for other, obstacle in {**obstacles, "lower": lower, "upper": upper}.items():
            if overlap_volume(placed, obstacle) > 0.01:
                raise ValueError(f"link: runs into the {other}")
    validate("link", link, 0)
    radiator_plate = place_radiator_plate()
    placed_parts = {"lower plate": lower, "upper plate": upper}
    for y in link_ys:
        placed_parts[f"link at {y:.0f}"] = place_link(link, y, frame_screw_z > 0)
    for name, part in placed_parts.items():
        if overlap_volume(part, radiator_plate) > 0.01:
            raise ValueError(f"{name}: runs into the radiator bracket")

    parts = {"lower": lower, "upper": upper}
    parts |= {f"{n}_template": template(p) for n, p in parts.items()}
    parts["link"] = link

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    for name, part in parts.items():
        export_step(part, str(OUTPUT_DIR / f"pump_bracket_{name}.step"))
        export_3mf(part, str(OUTPUT_DIR / f"pump_bracket_{name}.3mf"))
    print(f"Exported STEP and 3MF files to {OUTPUT_DIR}")

    show(
        parts["lower"],
        parts["upper"],
        *links,
        tray,
        pump,
        names=["lower", "upper", "lower link", "upper link", "tray", "pump"],
        alphas=[1.0, 1.0, 1.0, 1.0, 0.5, 0.3],
    )


if __name__ == "__main__":
    main()
