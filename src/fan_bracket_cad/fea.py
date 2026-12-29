"""Finite element check of the upper plate, to compare with strength.py.

Run with: scripts/dev uv run --extra fea python -m fan_bracket_cad.fea

Only the left half is modelled, as the plate is symmetrical.
"""

import argparse
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from build123d import Align, Box, Cylinder, Part, Pos

from cad_utils.fea import Region, Result, make_mesh, solve
from cad_utils.strength import GRAVITY, two_point_bending, two_point_deflection
from fan_bracket_cad import bracket as b
from fan_bracket_cad import strength as s

POISSON = 0.38               # typical for PETG
EDGE = 1.0                   # stress this close to a load or support is ignored

low = (Align.CENTER, Align.CENTER, Align.MIN)
fan_y = b.seam_y + b.fan_pitch / 2
screws = [p for p in b.fan_screws(fan_y) if p[0] < b.centre_x]
top_screw = max(screws, key=lambda p: p[1])
inserts = [p for p in b.upper_case_holes if p[0] < b.centre_x]
standoff_top = b.plate_thickness + b.standoff_height


def half_plate() -> Part:
    part = b.make_upper()
    for x, y in screws:
        # The screw breaks through the bridging layer
        part -= Pos(x, y, 0) * Cylinder(b.screw_dia / 2, 10, align=low)
    keep = Box(200, 600, 60, align=(Align.MAX, Align.CENTER, Align.CENTER))
    return part & (Pos(b.centre_x, 0, 0) * keep)


def near(points: list[b.Point], radius: float) -> Region:
    return lambda x: np.any(
        [np.hypot(x[0] - px, x[1] - py) < radius for px, py in points], axis=0
    )


def at_height(z: float, region: Region) -> Region:
    return lambda x: np.isclose(x[2], z, atol=1e-6) & region(x)


def on_steel(x: np.ndarray) -> np.ndarray:
    """Back of the plate where it lies on the case, outside the opening."""
    opening = (x[0] > 0) & (x[1] > 0) & (x[1] < b.hole_height)
    return np.isclose(x[2], 0, atol=1e-6) & ~opening


def hole_edge(x: np.ndarray) -> np.ndarray:
    along = (x[1] >= -1e-6) & (x[1] <= b.hole_height + 1e-6)
    return np.isclose(x[0], 0, atol=1e-6) & np.isclose(x[2], 0, atol=1e-6) & along


def in_insert(x: np.ndarray) -> np.ndarray:
    """Walls of the frame holes, over the depth of the insert."""
    top = b.plate_thickness + b.insert_boss_height
    return near(inserts, b.insert_hole_dia / 2 + 0.05)(x) & (
        x[2] > top - s.insert_length - 1e-6
    )


def report(name: str, r: Result, extra: Region) -> tuple[float, float, np.ndarray]:
    c = r.centres
    sag = abs(r.deflection(at_height(standoff_top, near([top_screw], 4.1)), 2))
    ignore = near(inserts, b.insert_hole_dia / 2 + EDGE)(c) | extra(c)
    stress = np.where(ignore, 0, r.von_mises)
    peak = int(stress.argmax())
    print(f"{name:<34}{sag:>8.3f} mm{stress[peak]:>8.2f} MPa at "
          f"({c[0, peak]:.0f}, {c[1, peak]:.0f}, {c[2, peak]:.1f})", flush=True)
    return sag, stress[peak], c[:, peak]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--size", type=float, default=3.0, help="mesh size, mm")
    parser.add_argument("--case", choices=["test", "away", "towards"])
    args = parser.parse_args()

    share = s.mass * GRAVITY / s.carrying
    knock = share * s.knock_g
    line = ((0.0, 0.0, 0.0), (0.0, b.hole_height, 0.0))
    mesh = make_mesh(half_plate(), args.size, (line,))
    print(f"mesh {args.size} mm: {len(mesh.tets)} elements")

    pocket = at_height(b.head_pocket_depth, near(screws, b.head_pocket_dia / 2 + 0.01))
    tops = at_height(standoff_top, near(screws, b.standoff_dia / 2 + 0.01))
    top_only = at_height(standoff_top, near([top_screw], b.standoff_dia / 2 + 0.01))
    middle = (lambda x: np.isclose(x[0], b.centre_x), (0,))
    n = len(screws)
    E = s.material.modulus

    cases = {
        # Resting on the two edges of the opening, only the top screws loaded
        "test": (f"hand-calculation case, {knock:.1f} N", top_only, -knock,
                 [middle, (hole_edge, (2,)),
                  (lambda x: hole_edge(x) & (x[1] < 1e-6), (1,))], None),
        # As mounted: the upper plate alone carries the whole load
        "away": ("mounted, knock away from steel", pocket, knock * n,
                 [middle, (in_insert, (0, 1, 2))], on_steel),
        "towards": ("mounted, knock towards steel", tops, -knock * n,
                    [middle, (in_insert, (0, 1, 2))], on_steel),
    }
    chosen = [args.case] if args.case else list(cases)

    def run(key: str) -> tuple[Result, float]:
        _, where, force, held, contact = cases[key]
        start = time.time()
        loads = [(where, (0, 0, force))]
        return solve(mesh, E, POISSON, loads, held, contact), time.time() - start

    # Each case is a separate CalculiX process, so they can run side by side
    with ThreadPoolExecutor(len(chosen)) as pool:
        for key, (result, seconds) in zip(chosen, pool.map(run, chosen)):
            edge = (lambda x: (abs(x[0]) < EDGE) & (x[2] < EDGE)) if key == "test" else (
                lambda x: np.zeros(x.shape[1], bool))
            report(cases[key][0], result, edge)
            print(f"  {mesh.points.size} unknowns, {seconds:.0f} s", flush=True)

    strip = (b.hole_width, s.inset, s.strip_width, b.plate_thickness)
    print(f"{'hand calculation':<34}{two_point_deflection(knock, *strip, E):>8.3f} mm"
          f"{two_point_bending(knock, *strip):>8.2f} MPa")


if __name__ == "__main__":
    main()
