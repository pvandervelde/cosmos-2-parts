"""
Two-part radiator bracket for the Cooler Master Cosmos 2 case.

The lower plate covers the 200 mm fan hole and the bottom of the 200 x 147 mm hole
above it, the upper plate covers the rest of that hole. An Alphacool NexXxoS ST30 X-Flow 240 is centred on
the seam, so each plate carries one 120 mm fan position. The seam's height sets the
height of the radiator's lower port, which has to be above the pump's outlet.

Dovetails on the lower plate press into the upper plate to line the two up. The
radiator, screwed to both, carries the load.

Stack: case metal -> plate -> 3 mm stand-offs -> radiator -> fans. The radiator
screws go in from the case side, so fit the radiator before mounting the plates.

Coordinates (mm), facing the panel:
    X - to the right.  X=0 is the left edge of the upper hole.
    Y - up.            Y=0 is the bottom edge of the upper hole.
    Z - towards the radiator. Z=0 is the face that lies against the case.
"""

from math import atan2, degrees, dist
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
    Sketch,
    add,
    export_step,
    extrude,
    fillet,
    make_face,
    offset,
)
from ocp_vscode import show

from cad_utils import export_3mf

OUTPUT_DIR = Path(__file__).resolve().parents[2] / "outputs"

Point = tuple[float, float]
Segment = tuple[Point, Point]

# ---------------- CASE: upper hole (measured) ----------------
hole_width = 147.0
hole_height = 200.0
overlap = 10.0
overlap_top = 2.0
centre_x = hole_width / 2

side_case_holes: list[Point] = [
    (x, y) for x in (-5.25, hole_width + 5.25) for y in (15.0, 100.0, 185.0)
]
# These sit at the radiator's edge.
bottom_case_holes: list[Point] = [(x, -4.0) for x in (11.0, hole_width - 11.0)]

# Connectors on the case beside the upper hole; the plate is notched around them.
connector_dia = 8.0
connector_clearance = 3.0    # all round
connector_offset = 23.0      # hole edge to connector centre, from the test print
connectors: list[Point] = [
    (-connector_offset, 141.0),
    (hole_width + connector_offset, 141.0),   # ASSUMED: mirrors the left one
]

# ---------------- CASE: lower fan hole (measured) ----------------
lower_width = 173.0          # centred under the upper hole
lower_height = 190.0         # bottom edge of the upper hole to that of the lower one
lower_overlap = 10.0         # sideways only
plate_width = lower_width + 2 * lower_overlap   # both plates
floor_clearance = 1.0        # to the bottom edge of the lower hole
plate_above_floor = 10.0     # measured: lower plate to the case floor

# The upper two sit at the radiator's edge, like the bottom_case_holes above.
lower_hole_spacing = 125.0   # left to right
fan_case_holes: list[Point] = [
    (centre_x + side * lower_hole_spacing / 2, y)
    for side in (-1, 1)
    for y in (-37.5, -162.5)
]

# ---------------- RADIATOR (Alphacool ST30 X-Flow 240) ----------------
radiator_size = (124.0, 293.0, 30.0)
fan_hole_spacing = 105.0     # standard for 120 mm fans
fan_pitch = 120.0            # ASSUMED: centre distance of the fan positions

plug_dia = 17.0
plug_height = 2.0
plug_inset = (24.5, 14.5)    # plug centre from the radiator's side and end
port_inset = 12.5            # lower port from the radiator's end, from the test fit

# ---------------- PLATES ----------------
plate_thickness = 2.5
corner_radius = 3.0
screw_dia = 4.0              # M3; 3.4 printed too tight
standoff_height = 3.0        # clears the radiator's 2 mm screw caps
standoff_dia = 8.0

# Screws: M3 with a flat-bottomed head, length measured below the head. The
# radiator screw heads sit in pockets on the case side.
screw_length = 6.0
head_height = 2.4            # ASSUMED: pan head
head_pocket_dia = 6.5        # ASSUMED: head up to 6 mm
head_pocket_depth = head_height + 0.1
# One printed layer closing the pocket, so it bridges without supports. The
# screw breaks through it.
bridge_layer = 0.2

vent_dia = 112.0
seam_y = 30.0                # the radiator is centred here
seam_gap = 0.3

case_holes = side_case_holes + bottom_case_holes + fan_case_holes
upper_case_holes = [p for p in case_holes if p[1] > seam_y]
lower_case_holes = [p for p in case_holes if p[1] < seam_y]

# Heat-set inserts for the case screws: CNC Kitchen M3 x 3.0. They are pressed in
# from the radiator side, so tightening the screws pulls them further in. The
# bosses have to fit in the gap under the radiator.
insert_hole_dia = 3.9
insert_hole_min_depth = 4.0
insert_min_wall = 1.6
insert_boss_dia = 9.0
insert_boss_height = 2.0

# Ribs, on the radiator side. Low ones run under the radiator, tall ones beside it.
rib_width = 2.4
low_rib_height = 2.0
tall_rib_height = 6.0
seam_rib_x = 5.0             # these touch at the seam, one on each plate

# Dovetail joint, in the strips either side of the radiator
dovetail_xs = (-10.0, hole_width + 10.0)
dovetail_neck = 8.0
dovetail_head = 14.0
dovetail_length = 10.0
dovetail_clearance = 0.15    # per side; raise it if the joint is too tight

max_print_size = 256.0       # Bambu Lab X1C


def fan_screws(fan_y: float) -> list[Point]:
    r = fan_hole_spacing / 2
    return [(centre_x + sx * r, fan_y + sy * r) for sx in (-1, 1) for sy in (-1, 1)]


def dovetails(clearance: float = 0.0) -> Sketch:
    """Outline of both dovetails, grown by `clearance` for the sockets."""
    neck, head = dovetail_neck / 2, dovetail_head / 2
    y0, y1 = seam_y, seam_y + dovetail_length
    root = y0 - 1.0          # reaches into the lower plate
    with BuildSketch() as sk:
        for x in dovetail_xs:
            with BuildLine():
                Polyline(
                    (x - neck, root),
                    (x - neck, y0),
                    (x - head, y1),
                    (x + head, y1),
                    (x + neck, y0),
                    (x + neck, root),
                    close=True,
                )
            make_face()
        fillet(sk.vertices().group_by(Axis.Y)[-1], radius=1.0)
        if clearance:
            offset(amount=clearance, mode=Mode.REPLACE)
    return sk.sketch


def mirrored(segments: list[Segment]) -> list[Segment]:
    """The segments plus their mirror images about the vertical centre line."""
    return segments + [
        ((2 * centre_x - ax, ay), (2 * centre_x - bx, by))
        for (ax, ay), (bx, by) in segments
    ]


def draw_ribs(segments: list[Segment], extend: float = 0.0) -> None:
    """Add each segment to the active sketch as a rib-wide bar.

    `extend` lengthens both ends, to fill the corner where two ribs meet.
    """
    for a, b in segments:
        with Locations(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)):
            Rectangle(
                dist(a, b) + 2 * extend,
                rib_width,
                rotation=degrees(atan2(b[1] - a[1], b[0] - a[0])),
            )


def make_plate(
    y_range: Point,
    fan_y: float,
    case_holes: list[Point],
    low_ribs: list[Segment],
    tall_ribs: list[Segment],
    tabs: Sketch | None = None,
    sockets: Sketch | None = None,
    notches: list[Point] | None = None,
) -> Part:
    """A plate with one fan vent, four radiator stand-offs and case holes."""
    y0, y1 = y_range
    top = Plane.XY.offset(plate_thickness)
    screws = fan_screws(fan_y)
    with BuildPart() as bp:
        with BuildSketch() as sk:
            with Locations((centre_x, (y0 + y1) / 2)):
                Rectangle(plate_width, y1 - y0)
            fillet(sk.vertices(), radius=corner_radius)
            if tabs:
                add(tabs)
            if sockets:
                add(sockets, mode=Mode.SUBTRACT)
            if notches:
                with Locations(*notches):
                    Circle(
                        connector_dia / 2 + connector_clearance, mode=Mode.SUBTRACT
                    )
            with Locations((centre_x, fan_y)):
                Circle(vent_dia / 2, mode=Mode.SUBTRACT)
        extrude(amount=plate_thickness)

        with BuildSketch(top), Locations(*screws):
            Circle(standoff_dia / 2)
        extrude(amount=standoff_height)

        # Cross in the vent, from screw to screw, and a rim around the vent.
        with BuildSketch():
            draw_ribs([(screws[0], screws[3]), (screws[1], screws[2])])
        extrude(amount=plate_thickness + low_rib_height)
        with BuildSketch(top):
            with Locations((centre_x, fan_y)):
                Circle(vent_dia / 2 + rib_width)
                Circle(vent_dia / 2, mode=Mode.SUBTRACT)
            draw_ribs(low_ribs)
        extrude(amount=low_rib_height)
        with BuildSketch(top):
            draw_ribs(tall_ribs, extend=rib_width / 2)
        extrude(amount=tall_rib_height)

        with BuildSketch(top), Locations(*case_holes):
            Circle(insert_boss_dia / 2)
        extrude(amount=insert_boss_height)
        with BuildSketch(), Locations(*case_holes):
            Circle(insert_hole_dia / 2)
        extrude(amount=plate_thickness + insert_boss_height, mode=Mode.SUBTRACT)

        with BuildSketch(), Locations(*screws):
            Circle(head_pocket_dia / 2)
        extrude(amount=head_pocket_depth, mode=Mode.SUBTRACT)
        above_bridge = Plane.XY.offset(head_pocket_depth + bridge_layer)
        with BuildSketch(above_bridge), Locations(*screws):
            Circle(screw_dia / 2)
        extrude(amount=plate_thickness + standoff_height, mode=Mode.SUBTRACT)
    return bp.part


def make_upper() -> Part:
    fan_y = seam_y + fan_pitch / 2
    rim = vent_dia / 2 + rib_width / 2
    side_x, y_top = seam_rib_x, 194.0
    y_low = seam_y + rib_width / 2   # draw_ribs extends it to the seam
    corner_x, corner_y = fan_screws(fan_y)[1]
    return make_plate(
        (seam_y, hole_height + overlap_top),
        fan_y,
        upper_case_holes,
        low_ribs=mirrored(
            [
                ((side_x, fan_y), (centre_x - rim, fan_y)),
                ((corner_x, corner_y), (side_x, corner_y + corner_x - side_x)),
            ]
        )
        + [((centre_x, fan_y + rim), (centre_x, y_top))],
        tall_ribs=mirrored(
            [
                ((side_x, y_low), (side_x, y_top)),
                ((side_x, y_top), (centre_x, y_top)),
            ]
        ),
        sockets=dovetails(dovetail_clearance),
        notches=connectors,
    )


def make_lower() -> Part:
    fan_y = seam_y - fan_pitch / 2
    rim = vent_dia / 2 + rib_width / 2
    side_x, y_low = -8.0, -175.0
    y_mid = seam_y - radiator_size[1] / 2 - 5.5   # just below the radiator
    # The side ribs meet the upper plate's at the seam, then step outwards
    # between the frame holes.
    y_high, step_y = seam_y - rib_width / 2, 8.0
    step_end = step_y - (seam_rib_x - side_x)
    corner_x, corner_y = fan_screws(fan_y)[0]
    top_x, top_y = fan_screws(fan_y)[1]
    return make_plate(
        (-lower_height + floor_clearance, seam_y - seam_gap),
        fan_y,
        lower_case_holes,
        low_ribs=mirrored(
            [
                ((side_x, fan_y), (centre_x - rim, fan_y)),
                ((corner_x, corner_y), (side_x, corner_y - corner_x + side_x)),
                ((top_x, top_y), (seam_rib_x, top_y - top_x + seam_rib_x)),
            ]
        )
        + [((centre_x, fan_y - rim), (centre_x, y_mid))],
        tall_ribs=mirrored(
            [
                ((seam_rib_x, step_y), (seam_rib_x, y_high)),
                ((side_x, step_end), (seam_rib_x, step_y)),
                ((side_x, y_low), (side_x, step_end)),
                ((side_x, y_low), (centre_x, y_low)),
                ((side_x, y_mid), (centre_x, y_mid)),
            ]
        )
        + [((centre_x, y_low), (centre_x, y_mid))],
        tabs=dovetails(),
    )


def make_radiator() -> Part:
    """Envelope of the radiator with its plugs, resting on the stand-offs."""
    width, length, _ = radiator_size
    z = plate_thickness + standoff_height
    dx, dy = width / 2 - plug_inset[0], length / 2 - plug_inset[1]
    with BuildPart() as bp:
        with Locations((centre_x, seam_y, z)):
            Box(*radiator_size, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Top left and bottom right
        with Locations(
            (centre_x - dx, seam_y + dy, z), (centre_x + dx, seam_y - dy, z)
        ):
            Cylinder(
                plug_dia / 2,
                plug_height,
                align=(Align.CENTER, Align.CENTER, Align.MAX),
            )
    return bp.part


def port_height() -> float:
    """Height of the radiator's lower port above the case floor."""
    port_y = seam_y - radiator_size[1] / 2 + port_inset
    return port_y - (floor_clearance - lower_height) + plate_above_floor


def overlap_volume(a: Part, b: Part) -> float:
    clash = a & b
    return sum(solid.volume for solid in clash.solids()) if clash else 0.0


def validate(name: str, part: Part, radiator: Part, hole_count: int) -> None:
    """Measure a plate and stop before export if it is wrong."""
    size = part.bounding_box().size
    holes = len(part.faces().sort_by(Axis.Z)[0].inner_wires())
    print(f"{name}: {size.X:.1f} x {size.Y:.1f} x {size.Z:.1f} mm, {holes} openings")
    if not part.is_valid or len(part.solids()) != 1:
        raise ValueError(f"{name}: not a single valid solid")
    if overlap_volume(part, radiator) > 0.01:
        raise ValueError(f"{name}: runs into the radiator or its plugs")
    if max(size.X, size.Y) > max_print_size:
        raise ValueError(f"{name}: does not fit the print bed")
    if holes != hole_count:
        raise ValueError(f"{name}: expected {hole_count} openings, found {holes}")


def main() -> None:
    under_head = plate_thickness + standoff_height - head_pocket_depth
    print(
        f"Radiator screws: {under_head:.1f} mm of plastic under the head, "
        f"{screw_length - under_head:.1f} mm into the radiator"
    )
    if under_head < 1.5:
        raise ValueError("radiator screw pockets are too deep")
    if plate_thickness + insert_boss_height < insert_hole_min_depth:
        raise ValueError("insert holes are too shallow")
    if (insert_boss_dia - insert_hole_dia) / 2 < insert_min_wall:
        raise ValueError("insert boss walls are too thin")

    upper, lower, radiator = make_upper(), make_lower(), make_radiator()
    # case holes + 4 radiator screws + 4 quarters of the vent
    validate("upper", upper, radiator, len(upper_case_holes) + 8)
    validate("lower", lower, radiator, len(lower_case_holes) + 8)
    if overlap_volume(upper, lower) > 0.01:
        raise ValueError("the plates run into each other")
    print(f"Lower radiator port: {port_height():.0f} mm above the case floor")

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    for name, part in (("upper", upper), ("lower", lower)):
        export_step(part, str(OUTPUT_DIR / f"radiator_bracket_{name}.step"))
        export_3mf(part, str(OUTPUT_DIR / f"radiator_bracket_{name}.3mf"))
    print(f"Exported STEP and 3MF files to {OUTPUT_DIR}")

    show(
        upper,
        lower,
        radiator,
        names=["upper", "lower", "radiator"],
        alphas=[1.0, 1.0, 0.3],
    )


if __name__ == "__main__":
    main()
