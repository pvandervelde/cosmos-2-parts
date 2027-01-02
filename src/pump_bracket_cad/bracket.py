"""
Two-part bracket for the pump and reservoir in the Cooler Master Cosmos 2 case.

It fills the 160 x 410 mm opening beside the motherboard tray and holds an
Alphacool Eisbecher Aurora D5 250 mm by its two 120 mm fan strips. One side is
screwed to the back of the tray, through the old rivet holes. The free side is
steadied by three adjustable links to the radiator bracket's frame screws. Two bars
between the plates and the strips carry the pump past the tray's folded edge, away
from the radiator's fans.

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
fan_thickness = 25.0         # measured, on the side facing the pump
radiator_depth = plate_thickness + standoff_height + radiator_size[2] + fan_thickness
min_radiator_clearance = 10.0
min_screw_access = 20.0      # fans to the strip screws: room for a screwdriver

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

# The plates' mounts are as close to the tray as its folded edge allows. The bars
# carry the pump further, so a screwdriver reaches the strips' screws beside the
# radiator's fans. Up to 70 is possible; the rest is for cables to the motherboard.
mount_x = 58.0
pump_shift = 35.0            # towards the tray
pump_x = mount_x - pump_shift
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
rib_top = 5.5                # just below the bars
side_rib_xs = (front_left + rib_width / 2, 128.0)

# Mounts for the bars: M4 x 16 screws from the back, where the radiator is not in
# the way, with sunk heads and with nuts in pockets at the front of the bar
mount_z = 6.0                # clears the tray's folded edge
strip_boss_dia = 12.0
m4_hole_dia = 4.4
m4_nut_width = 7.2           # across flats, 7.0 plus clearance
m4_nut_height = 3.2
m4_head_dia = 8.0            # of the pocket
m4_head_depth = 5.0
mount_screw_length = 16.0

# Bars that carry the pump's strips, one at each. The strips' M4 x 12 screws go in
# from the front, with nuts in pockets at the back of the bar.
bar_width = 16.0
bar_thickness = 10.5
bar_pocket_depth = 4.5
bar_nut_depth = 5.0          # mount screws' nuts, below the strips
strip_screw_length = 12.0
strip_z = mount_z + bar_thickness    # back of the strips

tray_screw_head = (6.0, 3.0)         # diameter and height

# Seam flanges
flange_thickness = 5.0       # each
flange_top = 5.5
flange_screw_xs = (14.0, 76.0, 139.0)
flange_screw_z = 1.5         # room for the heads and nuts above the panel
m3_hole_dia = 3.4

# Pass-through for the pump and LED cables, below the pump
cable_size = (60.0, 28.0)
cable_centre = (mount_x, 28.0)
# Channel from there to the back of the tray, below the strip that fills that space
cable_channel_y = (14.0, 32.0)

# Notch in the top edge, below the hole in the top of the case. The front panel's
# cables pass through, and its controller board: 55 x 100 mm and 20 mm high with its
# cables, end first.
notch_x = (25.0, 110.0)
notch_bottom = 336.0
notch_radius = 5.0

# Slots for the upper links, on the flat edge beside the right-hand rib, at the
# lowest and highest frame screws beside the radiator
link_ys = (frame_screw_ys[0], frame_screw_ys[-1])
link_slot_x = 139.0
link_slot_travel = 3.0       # up and down
m3_nut_width = 5.7           # across flats, 5.5 plus clearance
m3_nut_corners = 6.4
# Roofed channels in front of these slots hold the nuts, which go in at the top.
# The roof leaves room for the tip of an M3 x 12 screw.
nut_channel_height = 4.6
nut_channel_wall = 1.6
nut_channel_roof = 1.2

# ---------------- LINKS TO THE RADIATOR BRACKET ----------------
link_width = 16.0
link_thickness = 5.0
link_slot_width = 4.0        # these bridge when printed, so allow some sag
link_foot = 30.0             # along the pump plate
link_slot_start = 12.0       # of the foot's slot, from the outside of the wall
# The wall ends 1.5 mm before the radiator bracket's tall ribs
link_wall = 28.5             # along the radiator plate
link_wall_slot = (19.0, 27.0)   # from the outside of the foot
# Groove for the frame screw's nut, in a thicker part of the wall
link_nut_width = 5.6         # a snug fit
link_nut_depth = 2.6
link_nut_start = 17.0        # from the outside of the foot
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


def mount_holes(y: float) -> list[Point]:
    r = fan_hole_spacing / 2
    return [(mount_x - r, y), (mount_x + r, y)]


def strip_holes(y: float) -> list[Point]:
    return [(x - pump_shift, y) for x, y in mount_holes(y)]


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
    else:
        half = rib_width / 2
        (nx0, nx1), ny = notch_x, notch_bottom - half
        ribs += [
            ((left, ny), (right, ny)),
            ((nx0 - half, ny), (nx0 - half, end_y)),
            ((nx1 + half, ny), (nx1 + half, end_y)),
        ]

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
        with BuildSketch(back), Locations(*mount_holes(strip_y)):
            Circle(strip_boss_dia / 2)
        extrude(amount=mount_z - back_z)
        with Locations((boss_left, strip_y, 0)):     # room for the folded edge
            Box(
                strip_boss_dia,
                strip_boss_dia,
                mount_z,
                align=(Align.MAX, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )
        flange_y = seam_y + inside * flange_thickness / 2
        flange_centre = ((front_left + plate_right) / 2, flange_y)
        with BuildSketch(back), Locations(flange_centre):
            Rectangle(plate_right - front_left, flange_thickness)
        extrude(amount=flange_top - back_z)

        if upper:
            # Nut channels, open at the top
            low = link_slot_travel + m3_nut_corners / 2
            width = m3_nut_width + 2 * nut_channel_wall
            length = 2 * low + nut_channel_wall
            front = (Align.CENTER, Align.MIN, Align.MIN)
            with Locations(
                *[(link_slot_x, y - low - nut_channel_wall, panel_top) for y in link_ys]
            ):
                Box(width, length, nut_channel_height + nut_channel_roof, align=front)
            with Locations(*[(link_slot_x, y - low, panel_top) for y in link_ys]):
                Box(
                    m3_nut_width,
                    length,
                    nut_channel_height,
                    align=front,
                    mode=Mode.SUBTRACT,
                )
            slot_length = 2 * link_slot_travel + m3_hole_dia
            with BuildSketch(back), Locations(*[(link_slot_x, y) for y in link_ys]):
                SlotOverall(slot_length, m3_hole_dia, rotation=90)
            extrude(amount=panel_thickness, mode=Mode.SUBTRACT)

        # Tray inserts, notch and cable pass-through
        with BuildSketch(back):
            with Locations(*rivets):
                Circle(insert_hole_dia / 2)
            if upper:
                # Twice as high as needed, to leave the top open
                with Locations((sum(notch_x) / 2, y1)):
                    RectangleRounded(
                        notch_x[1] - notch_x[0], 2 * (y1 - notch_bottom), notch_radius
                    )
            else:
                with Locations(cable_centre):
                    RectangleRounded(*cable_size, 6.0)
                y_low, y_high = cable_channel_y
                with Locations((cable_centre[0] / 2, (y_low + y_high) / 2)):
                    Rectangle(cable_centre[0], y_high - y_low)
                with Locations(lower_link_slot):
                    SlotOverall(lower_link_slot_length, m3_hole_dia, rotation=90)
        extrude(amount=-back_z + flange_top, mode=Mode.SUBTRACT)

        # Mount screws. One printed layer closes each head's pocket, so it bridges
        # without supports; the screw breaks through it.
        with BuildSketch(back), Locations(*mount_holes(strip_y)):
            Circle(m4_head_dia / 2)
        extrude(amount=m4_head_depth, mode=Mode.SUBTRACT)
        above = back.offset(m4_head_depth + bridge_layer)
        with BuildSketch(above), Locations(*mount_holes(strip_y)):
            Circle(m4_hole_dia / 2)
        extrude(amount=mount_z - back_z, mode=Mode.SUBTRACT)

        # Seam screws
        with Locations(*[(x, flange_y, flange_screw_z) for x in flange_screw_xs]):
            Cylinder(
                m3_hole_dia / 2,
                flange_thickness + 1.0,
                rotation=(90, 0, 0),
                mode=Mode.SUBTRACT,
            )
    return bp.part


def make_bar() -> Part:
    """Bar between the plates' mounts and a strip, as printed: back down, with the
    left-hand mount screw at X=0. No supports needed.
    """
    mounts = [(0.0, 0.0), (fan_hole_spacing, 0.0)]
    strips = [(x - pump_shift, y) for x, y in mounts]
    with BuildPart() as bp:
        with BuildSketch(), Locations(((strips[0][0] + mounts[1][0]) / 2, 0)):
            SlotOverall(mounts[1][0] - strips[0][0] + bar_width, bar_width)
        extrude(amount=bar_thickness)
        with BuildSketch(), Locations(*mounts):
            Circle(m4_hole_dia / 2)
        extrude(amount=bar_thickness, mode=Mode.SUBTRACT)
        with BuildSketch(Plane.XY.offset(bar_thickness)), Locations(*mounts):
            RegularPolygon(m4_nut_width / 2 / cos(radians(30)), 6)
        extrude(amount=-bar_nut_depth, mode=Mode.SUBTRACT)
        # As in the plates, one layer closes each pocket at the back
        with BuildSketch(), Locations(*strips):
            RegularPolygon(m4_nut_width / 2 / cos(radians(30)), 6)
        extrude(amount=bar_pocket_depth, mode=Mode.SUBTRACT)
        above = Plane.XY.offset(bar_pocket_depth + bridge_layer)
        with BuildSketch(above), Locations(*strips):
            Circle(m4_hole_dia / 2)
        extrude(amount=bar_thickness, mode=Mode.SUBTRACT)
    return bp.part


def place_bar(bar: Part, y: float) -> Part:
    return bar.translate((*mount_holes(y)[0], mount_z))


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
        low = (Align.MIN, Align.MIN, Align.MIN)
        with Locations((t, link_nut_start, 0)):
            Box(link_nut_depth, link_wall - link_nut_start, link_width, align=low)
        with Locations((t, link_nut_start, (link_width - link_nut_width) / 2)):
            Box(
                link_nut_depth,
                link_wall - link_nut_start,
                link_nut_width,
                align=low,
                mode=Mode.SUBTRACT,
            )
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
    """The edge of the motherboard tray, with its folded edge and screw heads."""
    low = (Align.MAX, Align.MIN, Align.MIN)
    with BuildPart() as bp:
        Box(150.0, opening_height, tray_sheet, align=low)
        with Locations((tray_sheet, 0, 0)):
            Box(tray_sheet, opening_height, edge_height, align=low)
        # The heads of the screws that hold the bracket
        dia, height = tray_screw_head
        with Locations(*[(rivet_x, y, tray_sheet) for y in rivet_ys]):
            Cylinder(
                dia / 2, height, align=(Align.CENTER, Align.CENTER, Align.MIN)
            )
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
    # Plastic (and strip) between each screw's head and its nut, and the nut's pocket
    joints = {
        "mount": (
            mount_z - back_z - m4_head_depth + bar_thickness - bar_nut_depth,
            bar_nut_depth,
            mount_screw_length,
        ),
        "strip": (
            bar_thickness - bar_pocket_depth + strip_thickness,
            bar_pocket_depth,
            strip_screw_length,
        ),
    }
    for name, (clamped, pocket, length) in joints.items():
        tip = length - clamped - m4_nut_height
        print(f"{name.title()} screws: {tip:.1f} mm past the nut")
        if tip < 0:
            raise ValueError(f"{name} screws are too short")
        if length > clamped + pocket:
            raise ValueError(f"{name} screws stick out past the nut's pocket")


def check_radiator() -> None:
    clearance = opening_width - radiator_depth - (pump_x + pump_width / 2)
    print(f"Pump to radiator fans: {clearance:.1f} mm")
    if clearance < min_radiator_clearance:
        raise ValueError("the pump is too close to the radiator fans")
    access = opening_width - radiator_depth - strip_holes(0)[1][0]
    print(f"Strip screws to radiator fans: {access:.1f} mm")
    if access < min_screw_access:
        raise ValueError("the fans are in the way of the strip screws")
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
    lower_link, bar = make_lower_link(), make_bar()
    tray, pump = make_tray(), make_pump()
    obstacles = {"tray": tray, "pump": pump}
    # rivet holes + 2 screw pockets + link slots; the cable pass-through is open
    validate("lower", lower, 2 + 2 + 1, {**obstacles, "upper plate": upper})
    validate("upper", upper, 3 + 2 + 2, obstacles)
    # One link just above the seam, one at the top and one at the free lower corner
    links = [place_link(link, y, frame_screw_z > 0) for y in link_ys]
    links.append(place_lower_link(lower_link))
    validate("link", link, 0)
    validate("lower_link", lower_link, 0)
    validate("bar", bar, 4)
    bars = [place_bar(bar, y) for y in strip_ys]
    radiator_parts = place_radiator_parts()
    plates = {"lower plate": lower, "upper plate": upper}
    plates |= {"lower bar": bars[0], "upper bar": bars[1]}
    for name in ("lower bar", "upper bar"):
        for other in ("tray", "pump", "lower plate", "upper plate"):
            if overlap_volume(plates[name], {**obstacles, **plates}[other]) > 0.01:
                raise ValueError(f"{name}: runs into the {other}")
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
    parts |= {"link": link, "lower_link": lower_link, "bar": bar}

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    for name, part in parts.items():
        export_step(part, str(OUTPUT_DIR / f"pump_bracket_{name}.step"))
        export_3mf(part, str(OUTPUT_DIR / f"pump_bracket_{name}.3mf"))
    print(f"Exported STEP and 3MF files to {OUTPUT_DIR}")

    show(
        parts["lower"],
        parts["upper"],
        *links,
        *bars,
        tray,
        pump,
        *radiator_parts.values(),
        names=[
            "lower", "upper", "middle link", "upper link", "lower link",
            "lower bar", "upper bar", "tray", "pump",
            *radiator_parts,
        ],
        alphas=[1.0] * 7 + [0.5, 0.3, 0.5, 0.5, 0.2, 0.2],
    )


if __name__ == "__main__":
    main()
