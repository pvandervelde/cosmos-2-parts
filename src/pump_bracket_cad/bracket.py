"""
Two-part bracket for the pump and reservoir in the Cooler Master Cosmos 2 case.

It fills the 160 x 410 mm opening beside the motherboard tray and holds an
Alphacool Eisbecher Aurora D5 250 mm by its two 120 mm fan strips. One side is
screwed to the back of the tray, through the old rivet holes. The free side is
steadied by three adjustable links to the radiator bracket's frame screws.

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
    fan_case_holes,
    fan_hole_spacing,
    floor_clearance,
    insert_boss_height,
    insert_hole_dia,
    insert_hole_min_depth,
    insert_min_wall,
    lower_height,
    make_radiator,
    max_print_size,
    overlap_volume,
    plate_above_floor,
    plate_thickness,
    port_height,
    radiator_size,
    rib_width,
    side_case_holes,
    standoff_height,
)
from fan_bracket_cad.bracket import make_lower as make_lower_radiator_plate
from fan_bracket_cad.bracket import make_upper as make_upper_radiator_plate

OUTPUT_DIR = Path(__file__).resolve().parents[2] / "outputs"

# ---------------- CASE (measured) ----------------
opening_width = 160.0        # from the tray to the case's front panel
opening_height = 410.0       # from the case floor
rivet_x = -5.0
rivet_ys = (50.0, 160.0, 225.0, 305.0, 386.0)
edge_height = 5.0            # the tray's edge is folded towards the front
tray_sheet = 1.0             # ASSUMED

# ---------------- RADIATOR (on the front panel, see fan_bracket_cad) ----------------
fan_thickness = 25.0         # ASSUMED
radiator_depth = plate_thickness + standoff_height + radiator_size[2] + fan_thickness
min_radiator_clearance = 2.5

# Heights of the frame screws beside the radiator, which hold the links
radiator_origin_y = plate_above_floor + lower_height - floor_clearance
frame_screw_ys = sorted({y + radiator_origin_y for _, y in side_case_holes})

frame_screw_z = 13.0         # measured, in front of the tray's back face
# The frame screw below the radiator, which holds the lower link
lower_screw = min(fan_case_holes)
lower_screw_y = lower_screw[1] + radiator_origin_y
lower_screw_z = frame_screw_z + lower_screw[0] - side_case_holes[0][0]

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
# The loop only drains if this is not above the radiator's lower port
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
link_width = 16.0
link_thickness = 5.0
link_slot_width = 4.0        # these bridge when printed, so allow some sag
link_foot = 30.0             # along the pump plate
link_slot_start = 12.0       # of the foot's slot, from the outside of the wall
# The wall ends 1.5 mm before the radiator bracket's tall ribs
link_wall = 28.5             # along the radiator plate
link_wall_slot = (19.0, 27.0)   # from the outside of the foot
# Front panel to the insert bosses, which the wall rests on
radiator_bracket_depth = plate_thickness + insert_boss_height

# The lower link sits on the front of the pump plate. Its wall stands clear of the
# radiator bracket's tall ribs, and a pad reaches back to the insert boss.
lower_link_slot = (138.0, lower_screw_y)   # in the pump plate
lower_link_slot_length = 12.0
lower_link_left = 130.5      # clears the right-hand rib
lower_link_gap = 9.5         # front panel to the wall; the ribs are 8.5 high
lower_link_pad = 6.0         # half its height, around the screw
lower_link_slots = 8.0       # length of both slots in the link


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
                with Locations(lower_link_slot):
                    SlotOverall(lower_link_slot_length, m3_hole_dia, rotation=90)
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
        with BuildSketch(Plane.YZ), Locations((sum(link_wall_slot) / 2, link_width / 2)):
            SlotOverall(link_wall_slot[1] - link_wall_slot[0], link_slot_width)
        extrude(amount=t, mode=Mode.SUBTRACT)
    return bp.part


def make_lower_link() -> Part:
    """Link for the lower corner, also lying on its side as printed. X is as in the
    assembly and Y is the assembly's Z.
    """
    t = link_thickness
    wall = opening_width - lower_link_gap        # towards the front panel
    pad = opening_width - radiator_bracket_depth
    low, high = lower_screw_z - lower_link_pad, lower_screw_z + lower_link_pad
    with BuildPart() as bp:
        with BuildSketch() as sk:
            with BuildLine():
                Polyline(
                    (lower_link_left, panel_top), (wall, panel_top), (wall, low),
                    (pad, low), (pad, high), (wall - t, high),
                    (wall - t, panel_top + t), (lower_link_left, panel_top + t),
                    close=True,
                )
            make_face()
            corner = (wall - t, panel_top + t)
            fillet(sk.vertices().sort_by_distance(corner)[0], radius=2.0)
        extrude(amount=link_width)
        foot_slot = (lower_link_slot[0], link_width / 2)
        with BuildSketch(Plane.XZ.offset(-panel_top)), Locations(foot_slot):
            SlotOverall(lower_link_slots, link_slot_width)
        extrude(amount=-t, mode=Mode.SUBTRACT)
        wall_slot = (lower_screw_z, link_width / 2)
        with BuildSketch(Plane.YZ.offset(wall - t)), Locations(wall_slot):
            SlotOverall(lower_link_slots, link_slot_width)
        extrude(amount=pad - wall + t, mode=Mode.SUBTRACT)
    return bp.part


def place_lower_link(link: Part) -> Part:
    turned = link.rotate(Axis.X, 90)
    return turned.translate((0, lower_screw_y + link_width / 2, 0))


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


def place_radiator_parts() -> dict[str, Part]:
    """The radiator, its fans and its bracket, on the front panel."""
    z = frame_screw_z - side_case_holes[0][0]
    panel = Plane(
        origin=(opening_width, radiator_origin_y, z),
        x_dir=(0, 0, 1),
        z_dir=(-1, 0, 0),
    )
    radiator = make_radiator()
    box = radiator.bounding_box()
    centre = box.center()
    fans = Box(
        box.size.X,
        box.size.Y,
        fan_thickness,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    ).translate((centre.X, centre.Y, box.max.Z))
    parts = {
        "upper radiator plate": make_upper_radiator_plate(),
        "lower radiator plate": make_lower_radiator_plate(),
        "radiator": radiator,
        "fans": fans,
    }
    return {name: part.moved(panel.location) for name, part in parts.items()}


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
    reach = back_z - link_thickness
    start, end = (reach + s for s in link_wall_slot)
    if not start + link_slot_width / 2 <= frame_screw_z <= end - link_slot_width / 2:
        raise ValueError("the links' wall slots miss the frame screws")
    print(
        f"Pump outlet {pump_outlet_y:.0f} mm and radiator port {port_height():.0f} mm "
        "above the case floor"
    )
    if pump_outlet_y > port_height():
        raise ValueError("the pump outlet is above the radiator port: no draining")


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
    lower_link = make_lower_link()
    tray, pump = make_tray(), make_pump()
    obstacles = {"tray": tray, "pump": pump}
    # rivet holes + 2 nut pockets + the cable pass-through and link slots
    validate("lower", lower, 2 + 2 + 1 + 1, {**obstacles, "upper plate": upper})
    validate("upper", upper, 3 + 2 + 3, obstacles)
    # One link just above the seam, one at the top and one at the free lower corner
    link_ys = (frame_screw_ys[0], frame_screw_ys[-1])
    links = [place_link(link, y, frame_screw_z > 0) for y in link_ys]
    links.append(place_lower_link(lower_link))
    validate("link", link, 0)
    validate("lower_link", lower_link, 0)
    radiator_parts = place_radiator_parts()
    plates = {"lower plate": lower, "upper plate": upper}
    for name, part in [*plates.items(), ("pump", pump)]:
        for other, obstacle in radiator_parts.items():
            if overlap_volume(part, obstacle) > 0.01:
                raise ValueError(f"{name}: runs into the {other}")
    for placed in links:
        for other, obstacle in {**obstacles, **plates, **radiator_parts}.items():
            if overlap_volume(placed, obstacle) > 0.01:
                y = placed.bounding_box().center().Y
                raise ValueError(f"link at {y:.0f}: runs into the {other}")

    parts = {"lower": lower, "upper": upper}
    parts |= {f"{n}_template": template(p) for n, p in parts.items()}
    parts |= {"link": link, "lower_link": lower_link}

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
        *radiator_parts.values(),
        names=[
            "lower", "upper", "middle link", "upper link", "lower link", "tray", "pump",
            *radiator_parts,
        ],
        alphas=[1.0] * 5 + [0.5, 0.3, 0.5, 0.5, 0.2, 0.2],
    )


if __name__ == "__main__":
    main()
