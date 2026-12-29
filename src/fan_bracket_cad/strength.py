"""Strength estimate for the radiator bracket, using the model's dimensions.

Run with: scripts/dev uv run python -m fan_bracket_cad.strength

On the safe side:
  - only half of the radiator screws, and four of the frame inserts, carry load
  - the plate is a flat strip: the ribs, rim and cross are ignored
Not on the safe side, and left to the safety factors:
  - stress concentrations at holes and corners, print defects and creep
  - bending of the plate next to the frame inserts, which is not checked at all
  - bending of the lower plate. Its top radiator screws also hang over the open
    hole, close to the seam, so its strip is narrower than the upper plate's and
    depends on the ribs. Only fea.py checks it
A judgement call: the strip width, from load spreading at 45 degrees.

fea.py checks both plates without most of these simplifications.
"""

from cad_utils.strength import (
    GRAVITY,
    PETG_HF,
    Check,
    bearing,
    shear_out,
    tilt_force,
    tube_bending,
    two_point_bending,
    two_point_deflection,
)
from fan_bracket_cad import bracket as b

# ---------------- LOAD ----------------
radiator_mass = 0.52         # kg, retailer listings
other_mass = 1.48            # ASSUMED: two fans, coolant, hoses, rounded up
mass = radiator_mass + other_mass
mass_offset = 40.0           # ASSUMED: steel to centre of mass, mm
knock_g = 5.0                # ASSUMED: moving or bumping the case

# ---------------- REQUIRED SAFETY FACTORS ----------------
sf_permanent = 10.0          # years of load on warm plastic, so allow for creep
sf_knock = 3.0

carrying = 4                 # fasteners that share the load
insert_length = 3.0
screw_head_dia = 5.5         # smallest usual M3 head, gives the highest stress
material = PETG_HF

# ---------------- UPPER PLATE, over the open hole ----------------
# The top radiator screws hang between the left and right edges of the hole. The
# strip that carries them is taken to spread at 45 degrees towards the edge.
inset = b.fan_screws(b.seam_y + b.fan_pitch / 2)[1][0]
strip_width = b.standoff_dia + 2 * inset


def pull_checks(case: str, force: float, required: float) -> list[Check]:
    """Checks for `force` on one fastener, pulling away from the steel."""
    under_head = (
        b.plate_thickness + b.standoff_height - b.head_pocket_depth - b.bridge_layer
    )
    return [
        Check(
            f"{case}: upper plate bending",
            two_point_bending(
                force, b.hole_width, inset, strip_width, b.plate_thickness
            ),
            material.strength_xy,
            required,
        ),
        Check(
            f"{case}: radiator screw head pulling through",
            shear_out(force, screw_head_dia, under_head),
            material.shear_strength,
            required,
        ),
        Check(
            f"{case}: frame insert pulling out",
            shear_out(force, b.insert_hole_dia, insert_length),
            material.shear_strength,
            required,
        ),
    ]


def side_checks(case: str, force: float, required: float) -> list[Check]:
    """Checks for `force` on one fastener, along the plate."""
    return [
        Check(
            f"{case}: stand-off bending",
            tube_bending(force, b.standoff_height, b.standoff_dia, b.screw_dia),
            material.strength_z,
            required,
        ),
        Check(
            f"{case}: frame insert against its hole",
            bearing(force, b.insert_hole_dia, b.plate_thickness),
            material.strength_xy,
            required,
        ),
    ]


def main() -> int:
    weight = mass * GRAVITY
    share = weight / carrying

    # Upright, the weight also tips the radiator outwards about its lower end.
    bottom = b.seam_y - b.radiator_size[1] / 2
    rows = [
        (y - bottom, 2)
        for fan_y in (b.seam_y + b.fan_pitch / 2, b.seam_y - b.fan_pitch / 2)
        for y in sorted({y for _, y in b.fan_screws(fan_y)}, reverse=True)
    ]
    tilt = tilt_force(weight * mass_offset, rows, 0)

    checks = [
        *side_checks("Upright", share, sf_permanent),
        *pull_checks("Upright", tilt, sf_permanent),
        *side_checks("Knock", share * knock_g, sf_knock),
        *pull_checks("Knock", share * knock_g, sf_knock),
    ]

    print(f"{material.name}, {mass:.1f} kg, {b.plate_thickness} mm plates")
    print(f"{'check':<47}{'MPa':>6}{'limit':>7}{'SF':>7}{'need':>6}")
    for c in checks:
        print(
            f"{c.name:<47}{c.stress:>6.2f}{c.strength:>7.1f}"
            f"{c.safety_factor:>7.1f}{c.required:>6.0f}  {'ok' if c.ok else 'FAIL'}"
        )
    strip = (b.hole_width, inset, strip_width, b.plate_thickness, material.modulus)
    print("Upper plate deflection, ribs ignored:")
    print(f"  upright                      {two_point_deflection(tilt, *strip):.2f} mm")
    print(f"  case on its front or back    {two_point_deflection(share, *strip):.2f} mm")
    return 0 if all(c.ok for c in checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())
