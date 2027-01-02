"""Finite element check of the pump bracket, with the case knocked in any direction.

Run with: scripts/dev uv run --extra fea python -m pump_bracket_cad.fea

The plates, bars and links are one body, joined only around the screws; the rest of
each joint is an open gap. The inserts and the links' outer ends are held, and
the strip behind the tray rests against it. The pump is a rigid mass on the four
strip screws. Material, knock and safety factors are those of the radiator
bracket. Left out, and left to the safety factors: creep, print defects, screws
that slip, and the give of the radiator bracket.
"""

import argparse
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np
from build123d import Axis, Box, Cylinder, Part, Pos, Rot

from cad_utils.fea import Region, Result, make_mesh, solve, write_vtu
from cad_utils.fea_report import Arrow, View, write_report
from cad_utils.strength import GRAVITY, shear_out
from fan_bracket_cad.fea import EDGE, POISSON
from fan_bracket_cad.strength import (
    insert_length,
    knock_g,
    material,
    sf_knock,
    sf_permanent,
)
from pump_bracket_cad import bracket as b

# ---------------- JOINTS ----------------
joint_gap = 0.5
washer_dia = 7.0
strip_area_dia = 12.0        # of the bar, pressed on by the strip at each screw
strip_z = b.strip_z + joint_gap      # the bars are lifted off the plates by the gap

# ---------------- LOAD ----------------
pump_mass = 1.08             # kg, weighed
coolant_mass = 0.36          # data sheet: 360 ml
bracket_mass = 0.37          # printed solid, with the bars; counted as part of the pump
mass = pump_mass + coolant_mass + bracket_mass
pump_centre = np.array(      # ASSUMED height
    [b.pump_x, b.pump_bottom + 128.0, strip_z + b.pump_gap + b.pump_width / 2]
)

wall_x = b.opening_width - b.radiator_bracket_depth
link_ys = (b.frame_screw_ys[0], b.frame_screw_ys[-1])
# Where the links are clamped: to the pump plate (x, y, z) and to frame screws (y, z)
plugs = [(b.link_slot_x, y, b.back_z - joint_gap / 2) for y in link_ys]
plugs.append((*b.lower_link_slot, b.panel_top + joint_gap / 2))
frame_screws = [(y, b.frame_screw_z) for y in link_ys]
frame_screws.append((b.lower_screw_y, b.lower_screw_z))
mounts = [p for y in b.strip_ys for p in b.mount_holes(y)]
strip_screws = [p for y in b.strip_ys for p in b.strip_holes(y)]
rivets = [(b.rivet_x, y) for y in b.rivet_ys]

# The model is turned over, as the analysis needs the tray to be below the part
FLIP = np.array([-1.0, 1.0, -1.0])

WHAT = {
    "down": "The case is set down hard: the pump pushes down.",
    "up": "The case is knocked from below: the pump pushes up.",
    "tray": "The pump is thrown sideways, towards the motherboard tray.",
    "fans": "The pump is thrown sideways, towards the radiator and its fans.",
    "front": "The pump is thrown out, away from the motherboard tray's back.",
    "back": "The pump is thrown towards the cable side.",
}
CASES = {
    "down": (0, -1, 0),
    "up": (0, 1, 0),
    "tray": (-1, 0, 0),
    "fans": (1, 0, 0),
    "front": (0, 0, 1),
    "back": (0, 0, -1),
}


def make_body(links: bool) -> Part:
    """The whole bracket as one solid."""
    lower, upper = b.make_plate(False), b.make_plate(True)
    seam = Pos(80, b.seam_y + joint_gap / 2, 0) * Box(400, joint_gap, 100)
    for x in b.flange_screw_xs:
        pad = Rot(90, 0, 0) * Cylinder(washer_dia / 2, 2)
        seam -= Pos(x, b.seam_y + joint_gap / 2, b.flange_screw_z) * pad
    body = lower + (upper - seam)
    bar = b.make_bar()
    for y in b.strip_ys:
        body += Pos(0, 0, joint_gap) * b.place_bar(bar, y)
    for p in mounts:
        # The clamped screw is a plug, from the head's pocket to the nut's
        low, high = b.back_z + b.m4_head_depth, strip_z - b.bar_nut_depth
        body += Pos(*p, (low + high) / 2) * Cylinder(b.m4_hole_dia / 2, high - low)
        pad = Pos(*p, b.mount_z + joint_gap / 2) * Cylinder(washer_dia / 2, joint_gap)
        # The left-hand mounts are cut off beside the tray's folded edge
        body += pad - Pos(b.boss_left - 50, p[1], b.mount_z) * Box(100, 50, 50)
    if links:
        link = b.make_link()
        links = [
            Pos(0, 0, -joint_gap) * b.place_link(link, y, b.frame_screw_z > 0)
            for y in link_ys
        ]
        links.append(Pos(0, 0, joint_gap) * b.place_lower_link(b.make_lower_link()))
        for placed, plug in zip(links, plugs):
            # The slots cross here, so the clamped screw is a plug
            body += placed + Pos(*plug) * Cylinder(washer_dia / 2, 3)
    if len(body.solids()) != 1:
        raise ValueError(f"the model has {len(body.solids())} separate bodies")
    return body


def near(point: b.Point, radius: float) -> Region:
    return lambda x: np.hypot(x[0] - point[0], x[1] - point[1]) < radius


def strip_boss(point: b.Point) -> Region:
    around = near(point, strip_area_dia / 2)
    return lambda x: np.isclose(x[2], strip_z, atol=1e-6) & around(x)


def insert(point: b.Point) -> Region:
    around = near(point, b.insert_hole_dia / 2 + 0.05)
    # Pressed in from the back
    return lambda x: around(x) & (x[2] < b.back_z + insert_length + 1e-6)


def frame_screw(point: b.Point) -> Region:
    return lambda x: np.isclose(x[0], wall_x, atol=1e-6) & (
        np.hypot(x[1] - point[0], x[2] - point[1]) < washer_dia / 2
    )


def on_tray(x: np.ndarray) -> np.ndarray:
    return np.isclose(x[2], 0, atol=1e-6) & (x[0] < 1e-6)


def flipped(region: Region) -> Region:
    """`region` in bracket coordinates, for use on the turned model."""
    return lambda x: region(FLIP[:, None] * x)


def share_load(points: np.ndarray, force: np.ndarray, centre: np.ndarray) -> np.ndarray:
    """Forces at `points` that balance `force` at `centre`, as for a rigid pump."""
    arms = points - centre
    turning = [np.cross(np.eye(3), arm).T * -1 for arm in arms]
    balance = np.hstack([np.vstack([np.eye(3), t]) for t in turning])
    wanted = np.concatenate([force, np.zeros(3)])
    return np.linalg.lstsq(balance, wanted, rcond=None)[0].reshape(-1, 3)


def pump_shift(r: Result) -> float:
    """How far the pump's side moves towards the fans, turning with its bosses."""
    rows, moves = [], []
    for p in strip_screws:
        boss = flipped(strip_boss(p))
        x, y, z = *p, strip_z
        rows += [[1, 0, 0, 0, z, -y], [0, 1, 0, -z, 0, x], [0, 0, 1, y, -x, 0]]
        moves += [FLIP[axis] * r.deflection(boss, axis) for axis in range(3)]
    motion = np.linalg.lstsq(np.array(rows, float), np.array(moves), rcond=None)[0]
    middle = sum(b.strip_ys) / 2
    z = strip_z + b.pump_gap
    return max(
        (motion[:3] + np.cross(motion[3:], [b.pump_x + b.pump_width / 2, y, h]))[0]
        for y in (middle - b.reservoir_height / 2, middle + b.reservoir_height / 2)
        for h in (z, z + b.pump_width)
    )


def report(name: str, r: Result, links: bool) -> tuple[bool, dict[str, str]]:
    """Print the results of a knock. False if a safety factor is too low."""
    c = FLIP[:, None] * r.centres
    ignore = np.zeros(c.shape[1], bool)
    for p in rivets:
        ignore |= near(p, b.insert_hole_dia / 2 + EDGE)(c)
    margin = washer_dia / 2 + EDGE
    for p in mounts:
        ignore |= near(p, margin)(c) & (
            abs(c[2] - b.mount_z - joint_gap / 2) < joint_gap + EDGE
        )
    for x in b.flange_screw_xs:
        ignore |= (abs(c[1] - b.seam_y) < joint_gap + EDGE) & (
            np.hypot(c[0] - x, c[2] - b.flange_screw_z) < margin
        )
    if links:
        for x, y, z in plugs:
            ignore |= near((x, y), margin)(c) & (abs(c[2] - z) < 1.5 * joint_gap + EDGE)
        for y, z in frame_screws:
            ignore |= (c[0] > wall_x - b.link_thickness) & (
                np.hypot(c[1] - y, c[2] - z) < margin
            )
    stress = np.where(ignore, 0, r.von_mises)
    peak = int(stress.argmax())
    pull = max(abs(r.force(flipped(insert(p)))[2]) for p in rivets)
    moved = np.linalg.norm(r.displacement, axis=0).max()
    # Compared with the weakest direction, as the stress has none
    factors = (
        material.strength_z / stress[peak],
        material.shear_strength / shear_out(pull, b.insert_hole_dia, insert_length),
    )
    ok = min(factors) >= sf_knock
    if name == "down":           # the only load that is there for years
        ok &= min(factors) * knock_g >= sf_permanent
    print(
        f"{name:<7}{moved:>8.2f}{pump_shift(r):>8.2f}{pull:>8.0f}{factors[1]:>6.1f}"
        f"{stress[peak]:>8.2f}{factors[0]:>6.1f}  {'ok  ' if ok else 'FAIL'}"
        f"  at ({c[0, peak]:.0f}, {c[1, peak]:.0f}, {c[2, peak]:.1f})",
        flush=True,
    )
    shift = pump_shift(r)
    place = ", ".join(f"{v:.0f}" for v in c[:, peak])
    return bool(ok), {
        "Verdict": "OK" if ok else "Too weak",
        "Stress safety factor": f"{factors[0]:.1f} (needs {sf_knock:.0f})",
        "Highest stress": f"{stress[peak]:.1f} MPa at {place}",
        "Insert safety factor": f"{factors[1]:.1f} (needs {sf_knock:.0f})",
        "Highest pull on an insert": f"{pull:.0f} N",
        "Largest movement": f"{moved:.2f} mm",
        "Pump moves towards the fans": f"{shift:.2f} mm" if shift > 0.02 else "no",
    }


def arrows(r: Result, forces: np.ndarray, links: bool) -> list[Arrow]:
    """The pump's push on each strip screw, and how the supports push back."""
    found = [
        Arrow(f"Pump, screw {n}", np.array([*p, strip_z]), force, load=True)
        for n, (p, force) in enumerate(zip(strip_screws, forces), 1)
    ]
    for p in rivets:
        found.append(
            Arrow(
                f"Tray insert at {p[1]:.0f} mm",
                np.array([*p, b.back_z / 2]),
                FLIP * r.force(flipped(insert(p))),
            )
        )
    if links:
        for y, z in frame_screws:
            force = FLIP * r.force(flipped(frame_screw((y, z))))
            found.append(Arrow(f"Link at {y:.0f} mm", np.array([wall_x, y, z]), force))
    # CalculiX does not list the push of the tray's sheet, so it follows from the
    # balance of the other forces, and its place from their moments
    points, forces = FLIP[:, None] * r.mesh.points, FLIP[:, None] * r.forces
    sheet = -forces.sum(axis=1)
    moment = np.cross(points.T, forces.T).sum(axis=0)
    x, y = moment[1] / sheet[2], -moment[0] / sheet[2]
    if abs(sheet[2]) > 1 and not (
        sheet[2] < 0 and b.tongue_left <= x <= 0 and b.tongue_y[0] <= y <= b.tongue_y[1]
    ):
        raise RuntimeError(f"the tray pushes with {sheet} N at ({x:.0f}, {y:.0f})")
    found.append(Arrow("Tray sheet, in total", np.array([x, y, 0.0]), sheet))
    return found


def save(folder: Path, views: list[View], results: dict[str, Result]) -> None:
    folder.mkdir(parents=True, exist_ok=True)
    for name, r in results.items():
        points = FLIP[:, None] * r.mesh.points
        turned = replace(
            r, mesh=replace(r.mesh, points=points),
            displacement=FLIP[:, None] * r.displacement,
        )
        write_vtu(folder / f"pump_bracket_{name}.vtu", turned)
    _, _, faces = r.mesh.surface()
    title = f"Pump bracket: {knock_g:.0f} g knock, {mass:.2f} kg"
    write_report(
        folder / "pump_bracket.html", title, points, r.mesh.tets, faces[:, :3], views,
        limit=material.strength_z / sf_knock,
    )
    print(f"Report: {folder / 'pump_bracket.html'}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--size", type=float, default=7.5, help="mesh size, mm")
    parser.add_argument("--case", choices=list(CASES), action="append")
    parser.add_argument("--no-links", action="store_true")
    parser.add_argument("--save", action="store_true",
                        help="write a 3D report and ParaView files to outputs/fea")
    args = parser.parse_args()
    links = not args.no_links

    edges = ((b.tongue_y[0], b.seam_y), (b.seam_y + joint_gap, b.tongue_y[1]))
    lines = tuple(((0.0, y0, 0.0), (0.0, y1, 0.0)) for y0, y1 in edges)
    mesh = make_mesh(make_body(links).rotate(Axis.Y, 180), args.size, lines)
    print(f"mesh {args.size} mm: {len(mesh.tets)} elements, {mesh.points.size} unknowns")

    supports = [(flipped(insert(p)), (0, 1, 2)) for p in rivets]
    if links:
        supports += [(flipped(frame_screw(s)), (0, 1, 2)) for s in frame_screws]
    points = np.array([(*p, strip_z) for p in strip_screws])
    chosen = args.case or list(CASES)

    def shares(name: str) -> np.ndarray:
        force = np.array(CASES[name]) * mass * GRAVITY * knock_g
        return share_load(points, force, pump_centre)

    def run(name: str) -> tuple[Result, float]:
        loads = [
            (flipped(strip_boss(p)), tuple(FLIP * f))
            for p, f in zip(strip_screws, shares(name))
        ]
        start = time.time()
        result = solve(
            mesh, material.modulus, POISSON, loads, supports, flipped(on_tray)
        )
        return result, time.time() - start

    print(f"{knock_g:.0f} g knock, {mass:.2f} kg, {'with' if links else 'WITHOUT'} links;"
          f" safety factors (SF) must be {sf_knock:.0f}")
    print(f"{'towards':<7}{'moves':>8}{'to fans':>8}{'insert':>8}{'SF':>6}"
          f"{'stress':>8}{'SF':>6}")
    print(f"{'':<7}{'mm':>8}{'mm':>8}{'N':>8}{'':>6}{'MPa':>8}")
    ok, seconds = True, 0.0
    views, results = [], {}
    # Each case is a separate CalculiX process, so they can run side by side
    with ThreadPoolExecutor(len(chosen)) as pool:
        for name, (result, took) in zip(chosen, pool.map(run, chosen)):
            passed, summary = report(name, result, links)
            ok &= passed
            results[name] = result
            views.append(
                View(
                    f"Towards {name}" if name not in ("up", "down") else name.title(),
                    WHAT[name], FLIP[:, None] * result.displacement, result.von_mises,
                    arrows(result, shares(name), links), summary,
                )
            )
            seconds = max(seconds, took)
    print(f"slowest case: {seconds:.0f} s")
    if args.save:
        save(b.OUTPUT_DIR / "fea", views, results)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
