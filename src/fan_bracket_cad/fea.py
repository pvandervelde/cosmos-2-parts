"""Finite element check of both plates, to compare with strength.py.

Run with: scripts/dev uv run --extra fea python -m fan_bracket_cad.fea

Three models, each only the left half as the plates are symmetrical:
  - both: as mounted, with the radiator joining the plates. The radiator is a pair
    of solid plastic bars along the screws, far softer than the real one. The
    dovetails and the ribs touching at the seam are taken to carry nothing.
  - upper, lower: one plate on its own that carries the whole load, without help
    from the radiator. This is a worst case that can't happen once assembled.
"""

import argparse
import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

import numpy as np
from build123d import Align, Box, Cylinder, Part, Pos

from cad_utils.fea import Line, Region, Result, make_mesh, solve
from cad_utils.strength import GRAVITY, two_point_bending, two_point_deflection
from fan_bracket_cad import bracket as b
from fan_bracket_cad import strength as s

POISSON = 0.38               # typical for PETG
EDGE = 1.0                   # stress this close to a load or support is ignored

# ASSUMED: the lower opening is a circle that just fits its measured size
fan_opening_y = -b.lower_height + b.lower_width / 2 + 3.5

low = (Align.CENTER, Align.CENTER, Align.MIN)
standoff_top = b.plate_thickness + b.standoff_height


def left(points: list[b.Point]) -> list[b.Point]:
    return [p for p in points if p[0] < b.centre_x]


@dataclass
class Plate:
    make: Callable[[], Part]
    fan_ys: tuple[float, ...]
    case_holes: list[b.Point]
    lines: tuple[Line, ...]  # edges of the upper opening behind the plate

    @property
    def screws(self) -> list[b.Point]:
        return left([p for y in self.fan_ys for p in b.fan_screws(y)])

    @property
    def inserts(self) -> list[b.Point]:
        return left(self.case_holes)

    @property
    def top_screw(self) -> b.Point:
        return max(self.screws, key=lambda p: p[1])

    def half(self) -> Part:
        part = self.make()
        for x, y in self.screws:
            # The screw breaks through the bridging layer
            part -= Pos(x, y, 0) * Cylinder(b.screw_dia / 2, standoff_top, align=low)
        keep = Box(200, 600, 60, align=(Align.MAX, Align.CENTER, Align.CENTER))
        return part & (Pos(b.centre_x, 0, 0) * keep)


bar_width, bar_height = 20.0, 15.0


def make_both() -> Part:
    """The plates, joined only by bars in place of the radiator."""
    slit = Pos(b.centre_x, b.seam_y, b.plate_thickness) * Box(
        b.plate_width, 2 * b.seam_gap, 20, align=low
    )
    part = b.make_upper() + (b.make_lower() - slit)
    for x in {x for x, _ in b.fan_screws(0)}:
        part += Pos(x, b.seam_y, standoff_top) * Box(
            bar_width, b.radiator_size[1], bar_height, align=low
        )
    return part


def in_bar(x: np.ndarray) -> np.ndarray:
    bar_x = b.fan_screws(0)[0][0]
    return (
        (abs(x[0] - bar_x) < bar_width / 2)
        & (abs(x[1] - b.seam_y) < b.radiator_size[1] / 2)
        & (x[2] > standoff_top)
    )


plates = {
    "upper": Plate(
        b.make_upper,
        (b.seam_y + b.fan_pitch / 2,),
        b.upper_case_holes,
        (((0.0, b.seam_y, 0.0), (0.0, b.hole_height, 0.0)),),
    ),
    "lower": Plate(
        b.make_lower,
        (b.seam_y - b.fan_pitch / 2,),
        b.lower_case_holes,
        (
            ((0.0, 0.0, 0.0), (0.0, b.seam_y - b.seam_gap, 0.0)),
            ((0.0, 0.0, 0.0), (b.centre_x, 0.0, 0.0)),
        ),
    ),
}
plates["both"] = Plate(
    make_both,
    plates["lower"].fan_ys + plates["upper"].fan_ys,
    b.case_holes,
    plates["upper"].lines + plates["lower"].lines,
)


def near(points: list[b.Point], radius: float) -> Region:
    return lambda x: np.any(
        [np.hypot(x[0] - px, x[1] - py) < radius for px, py in points], axis=0
    )


def at_height(z: float, region: Region) -> Region:
    return lambda x: np.isclose(x[2], z, atol=1e-6) & region(x)


def on_steel(x: np.ndarray) -> np.ndarray:
    """Back of a plate where it lies on the case, outside the openings."""
    upper = (x[0] > 1e-6) & (x[1] > 1e-6) & (x[1] < b.hole_height)
    fan = np.hypot(x[0] - b.centre_x, x[1] - fan_opening_y) < b.lower_width / 2
    return np.isclose(x[2], 0, atol=1e-6) & ~upper & ~fan


def hole_edge(x: np.ndarray) -> np.ndarray:
    along = (x[1] >= b.seam_y - 1e-6) & (x[1] <= b.hole_height + 1e-6)
    return np.isclose(x[0], 0, atol=1e-6) & np.isclose(x[2], 0, atol=1e-6) & along


def in_insert(inserts: list[b.Point]) -> Region:
    """Walls of the frame holes, over the depth of the insert."""
    top = b.plate_thickness + b.insert_boss_height
    walls = near(inserts, b.insert_hole_dia / 2 + 0.05)
    return lambda x: walls(x) & (x[2] > top - s.insert_length - 1e-6)


def report(name: str, r: Result, plate: Plate, extra: Region | None) -> None:
    c = r.centres
    sag = abs(r.deflection(at_height(standoff_top, near([plate.top_screw], 4.1)), 2))
    ignore = near(plate.inserts, b.insert_hole_dia / 2 + EDGE)(c)
    if extra:
        ignore |= extra(c)
    stress = np.where(ignore, 0, r.von_mises)
    if name.startswith("both"):
        stress[in_bar(c)] = 0
    peak = int(stress.argmax())
    print(
        f"{name:<40}{sag:>7.3f} mm{stress[peak]:>7.2f} MPa at "
        f"({c[0, peak]:.0f}, {c[1, peak]:.0f}, {c[2, peak]:.1f}), safety factor "
        f"{s.material.strength_xy / stress[peak]:.1f} along the layers, "
        f"{s.material.strength_z / stress[peak]:.1f} between them",
        flush=True,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--size", type=float, default=3.0, help="mesh size, mm")
    parser.add_argument("--plate", choices=list(plates))
    parser.add_argument("--case", choices=["test", "away", "towards"])
    args = parser.parse_args()

    knock = s.mass * GRAVITY / s.carrying * s.knock_g
    E = s.material.modulus
    middle = (lambda x: np.isclose(x[0], b.centre_x), (0,))
    chosen = [n for n in plates if args.plate in (None, n)]
    # Gmsh can only make one mesh at a time
    meshes = {n: make_mesh(plates[n].half(), args.size, plates[n].lines) for n in chosen}
    for name, mesh in meshes.items():
        print(f"{name}: mesh {args.size} mm, {len(mesh.tets)} elements")

    jobs = []
    for name in chosen:
        plate = plates[name]
        screws, n = plate.screws, len(plate.screws)
        pocket = near(screws, b.head_pocket_dia / 2 + 0.01)
        tops = near(screws, b.standoff_dia / 2 + 0.01)
        top_only = near([plate.top_screw], b.standoff_dia / 2 + 0.01)
        mounted = [middle, (in_insert(plate.inserts), (0, 1, 2))]
        cases = {
            "away": (f"{name}, knock away from steel",
                     at_height(b.head_pocket_depth, pocket), knock * n,
                     mounted, on_steel),
            "towards": (f"{name}, knock towards steel",
                        at_height(standoff_top, tops), -knock * n,
                        mounted, on_steel),
        }
        if name == "both":
            front = standoff_top + bar_height
            cases = {
                key: (label, at_height(front, lambda x: x[0] < b.centre_x),
                      sign * s.mass * GRAVITY * s.knock_g / 2, held, contact)
                for (key, (label, _, _, held, contact)), sign
                in zip(cases.items(), (1, -1))
            }
        if name == "upper":
            # Resting on the two edges of the opening, only the top screws loaded
            cases["test"] = (
                f"{name}, hand-calculation case, {knock:.1f} N",
                at_height(standoff_top, top_only), -knock,
                [middle, (hole_edge, (2,)),
                 (lambda x: hole_edge(x) & (x[1] < b.seam_y + 1e-6), (1,))], None,
            )
        jobs += [(name, key, *case) for key, case in cases.items()
                 if args.case in (None, key)]
    if not jobs:
        parser.error("only the upper plate has a test case")

    def run(job: tuple) -> tuple[Result, float]:
        name, _, _, where, force, held, contact = job
        start = time.time()
        loads = [(where, (0, 0, force))]
        result = solve(meshes[name], E, POISSON, loads, held, contact)
        return result, time.time() - start

    # Each case is a separate CalculiX process, so they can run side by side
    with ThreadPoolExecutor(len(jobs)) as pool:
        for job, (result, seconds) in zip(jobs, pool.map(run, jobs)):
            edge = (lambda x: (abs(x[0]) < EDGE) & (x[2] < EDGE)) \
                if job[1] == "test" else None
            report(job[2], result, plates[job[0]], edge)
            print(f"  {result.mesh.points.size} unknowns, {seconds:.0f} s", flush=True)

    strip = (b.hole_width, s.inset, s.strip_width, b.plate_thickness)
    print(f"{'hand calculation, upper plate':<40}"
          f"{two_point_deflection(knock, *strip, E):>7.3f} mm"
          f"{two_point_bending(knock, *strip):>7.2f} MPa")


if __name__ == "__main__":
    main()
