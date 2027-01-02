"""Linear-elastic finite element analysis of build123d parts with CalculiX.

Units: N, mm, MPa. Needs the `fea` extra, and CalculiX (`ccx`), which is in the
tool container. Gmsh makes the mesh and CalculiX does the analysis; this module
only writes its input and reads its results. The material is treated as uniform
and equally stiff in all directions, and deflections as small.
"""

import os
import re
import subprocess
import tempfile
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from pathlib import Path

import gmsh
import meshio
import numpy as np
from build123d import Part, export_step

Line = tuple[tuple[float, float, float], tuple[float, float, float]]
Region = Callable[[np.ndarray], np.ndarray]  # coordinates (3, n) -> mask (n,)

# Corners, then middle nodes, of CalculiX faces S1 to S4 of a 10-node tetrahedron
FACES = np.array(
    [[0, 1, 2, 4, 5, 6], [0, 3, 1, 7, 8, 4], [1, 3, 2, 8, 9, 5], [2, 3, 0, 9, 7, 6]]
)


@dataclass
class Mesh:
    points: np.ndarray  # (3, n)
    tets: np.ndarray  # (elements, 10): corners first, then middles of the edges

    def surface(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Outer faces: element index, face number (0 to 3) and the six nodes."""
        nodes = self.tets[:, FACES].reshape(-1, 6)
        corners = np.sort(nodes[:, :3], axis=1)
        _, first, count = np.unique(
            corners, axis=0, return_index=True, return_counts=True
        )
        outer = np.sort(first[count == 1])
        return outer // 4, outer % 4, nodes[outer]

    def faces_in(self, region: Region) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Outer faces that lie completely in `region`."""
        element, face, nodes = self.surface()
        inside = region(self.points)[nodes].all(axis=1)
        if not inside.any():
            raise ValueError("no surface in a load or contact region")
        return element[inside], face[inside], nodes[inside]


def make_mesh(part: Part, size: float, lines: tuple[Line, ...] = ()) -> Mesh:
    """Tetrahedral mesh. `lines` on the surface become mesh edges."""
    with tempfile.TemporaryDirectory() as folder:
        step, msh = Path(folder, "part.step"), Path(folder, "part.msh")
        export_step(part, str(step))
        gmsh.initialize()
        try:
            gmsh.option.setNumber("General.Terminal", 0)
            gmsh.option.setNumber("Mesh.MeshSizeMax", size)
            gmsh.option.setNumber("Mesh.MeshSizeMin", size / 4)
            gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 12)
            gmsh.option.setNumber("Mesh.MshFileVersion", 2.2)
            # Straight edges, as curved ones can turn small elements inside out
            gmsh.option.setNumber("Mesh.SecondOrderLinear", 1)
            volumes = gmsh.model.occ.importShapes(str(step), highestDimOnly=True)
            tools = []
            for a, b in lines:
                ends = [gmsh.model.occ.addPoint(*p) for p in (a, b)]
                tools.append((1, gmsh.model.occ.addLine(*ends)))
            if tools:
                gmsh.model.occ.fragment(volumes, tools)
            gmsh.model.occ.synchronize()
            solids = [tag for _, tag in gmsh.model.getEntities(3)]
            gmsh.model.addPhysicalGroup(3, solids)
            gmsh.model.mesh.generate(3)
            gmsh.model.mesh.setOrder(2)
            gmsh.write(str(msh))
        finally:
            gmsh.finalize()
        data = meshio.read(msh)
    # Drop points that only belong to the construction lines
    used, tets = np.unique(data.cells_dict["tetra10"], return_inverse=True)
    return Mesh(data.points[used].T, tets.reshape(-1, 10))


def write_vtu(path: Path, result: "Result") -> None:
    """Save the results for ParaView and other viewers."""
    mesh = result.mesh
    meshio.write_points_cells(
        path,
        mesh.points.T,
        [("tetra10", mesh.tets)],
        point_data={"displacement_mm": result.displacement.T},
        cell_data={"von_mises_MPa": [result.von_mises]},
    )


@dataclass
class Result:
    mesh: Mesh
    displacement: np.ndarray  # (3, n)
    von_mises: np.ndarray  # one mean value per element
    forces: np.ndarray  # (3, n), on the part from its supports and loads

    @property
    def centres(self) -> np.ndarray:
        """Element centres (3, elements)."""
        return self.mesh.points[:, self.mesh.tets[:, :4]].mean(axis=2)

    def deflection(self, region: Region, axis: int) -> float:
        """Mean movement of the element corners in `region` along `axis`."""
        corners = np.unique(self.mesh.tets[:, :4])
        nodes = corners[region(self.mesh.points[:, corners])]
        if not nodes.size:
            raise ValueError("no mesh nodes in the region")
        return float(self.displacement[axis, nodes].mean())

    def force(self, region: Region) -> np.ndarray:
        """Total force on the part from the support in `region`."""
        nodes = region(self.mesh.points)
        if not nodes.any():
            raise ValueError("no mesh nodes in the region")
        return self.forces[:, nodes].sum(axis=1)


def _nodal_forces(mesh: Mesh, region: Region, vector: Iterable[float]) -> np.ndarray:
    """Forces that spread `vector` evenly over the surface in `region`."""
    _, _, faces = mesh.faces_in(region)
    a, b, c = (mesh.points[:, faces[:, i]] for i in range(3))
    area = np.linalg.norm(np.cross((b - a).T, (c - a).T), axis=1) / 2
    share = np.zeros(mesh.points.shape[1])
    # An even pressure on a quadratic triangle acts on its middle nodes only
    np.add.at(share, faces[:, 3:], (area / 3 / area.sum())[:, None])
    return np.outer(share, tuple(vector))


def _contact(mesh: Mesh, region: Region, modulus: float) -> tuple[str, str]:
    """Model and step input for a fixed block just below the `region` surface."""
    # Contact pressure per mm of overlap: stiff enough to act as rigid. Ten
    # times stiffer changed the fan bracket's movement by up to 2% and its peak
    # stress by up to 8%, but took two to three times as long.
    stiffness = 5 * modulus
    element, face, nodes = mesh.faces_in(region)
    touching = mesh.points[:, np.unique(nodes)]
    (x0, y0, z), (x1, y1, _) = touching.min(axis=1) - 5, touching.max(axis=1) + 5
    top = z + 5
    corners = [(x, y, h) for h in (top - 5, top)
               for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
    n, e = mesh.points.shape[1], len(mesh.tets) + 1
    ids = range(n + 1, n + 9)
    model = ["*NODE, NSET=NBLOCK"]
    model += [f"{i}, {x:.9g}, {y:.9g}, {h:.9g}" for i, (x, y, h) in zip(ids, corners)]
    model += ["*ELEMENT, TYPE=C3D8, ELSET=BLOCK", f"{e}, " + ", ".join(map(str, ids)),
              "*SOLID SECTION, ELSET=BLOCK, MATERIAL=PART",
              "*SURFACE, NAME=REST"]
    model += [f"{i + 1}, S{f + 1}" for i, f in zip(element, face)]
    model += ["*SURFACE, NAME=STOP", f"{e}, S2",
              "*SURFACE INTERACTION, NAME=TOUCH",
              "*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR",
              f"{stiffness:.9g}",
              "*CONTACT PAIR, INTERACTION=TOUCH, TYPE=SURFACE TO SURFACE",
              "REST, STOP"]
    return "\n".join(model) + "\n", "*BOUNDARY\nNBLOCK, 1, 3\n"


def _read_last(text: str, heading: str, columns: int) -> np.ndarray:
    """The last table in a CalculiX .dat file whose title starts with `heading`."""
    parts = re.split(rf"^ *{heading}.*and time +(\S+) *$", text, flags=re.MULTILINE)
    if len(parts) < 3 or abs(float(parts[-2]) - 1) > 1e-6:
        raise RuntimeError(f"CalculiX did not finish: no final {heading}")
    rows = []
    for line in parts[-1].strip().splitlines():
        values = line.split()
        if len(values) != columns:
            break
        rows.append(values)
    return np.array(rows, dtype=float)


def _run(deck: str) -> str:
    """Run CalculiX and return the contents of its .dat file."""
    with tempfile.TemporaryDirectory() as folder:
        Path(folder, "job.inp").write_text(deck)
        threads = os.environ.get("OMP_NUM_THREADS", "4")
        done = subprocess.run(
            ["ccx", "-i", "job"],
            cwd=folder, capture_output=True, text=True, check=False,
            # The equation solver of CalculiX 2.20 sometimes gives wrong answers,
            # without an error, when it uses more than one thread
            env={**os.environ, "OMP_NUM_THREADS": threads,
                 "CCX_NPROC_EQUATION_SOLVER": "1"},
        )
        if done.returncode or "*ERROR" in done.stdout:
            raise RuntimeError(f"CalculiX failed:\n{done.stdout[-3000:]}{done.stderr}")
        return Path(folder, "job.dat").read_text()


def solve(
    mesh: Mesh,
    modulus: float,
    poisson: float,
    loads: list[tuple[Region, tuple[float, float, float]]],
    supports: list[tuple[Region, tuple[int, ...]]],
    contact: Region | None = None,
) -> Result:
    """Spread each load over its surface region, and hold the support regions.

    `supports` lists the held axes (0, 1, 2 for X, Y, Z). `contact` marks a flat
    surface that rests on something rigid below: it may lift, but not move to -Z.
    """
    force = sum(_nodal_forces(mesh, region, vector) for region, vector in loads)
    held = np.zeros(mesh.points.shape, dtype=bool)
    for region, axes in supports:
        held[np.ix_(axes, np.flatnonzero(region(mesh.points)))] = True

    model, fixed = _contact(mesh, contact, modulus) if contact else ("", "")
    deck = ["*NODE, NSET=NPART"]
    deck += [f"{i}, {x:.9g}, {y:.9g}, {z:.9g}"
             for i, (x, y, z) in enumerate(mesh.points.T, 1)]
    deck.append("*ELEMENT, TYPE=C3D10, ELSET=EPART")
    deck += [f"{i}, " + ", ".join(map(str, tet))
             for i, tet in enumerate(mesh.tets + 1, 1)]
    deck += ["*MATERIAL, NAME=PART", "*ELASTIC", f"{modulus:.9g}, {poisson:.9g}",
             "*SOLID SECTION, ELSET=EPART, MATERIAL=PART"]
    deck.append(model + "*STEP\n*STATIC\n1., 1.")
    deck.append(fixed + "*BOUNDARY")
    deck += [f"{n + 1}, {axis + 1}" for axis, n in np.argwhere(held)]
    deck.append("*CLOAD")
    deck += [f"{n + 1}, {axis + 1}, {force[n, axis]:.9g}"
             for n, axis in np.argwhere(force)]
    deck += ["*NODE PRINT, NSET=NPART", "U, RF", "*EL PRINT, ELSET=EPART", "S",
             "*END STEP", ""]
    text = _run("\n".join(deck))

    moved = _read_last(text, "displacements", 4)
    reaction = _read_last(text, "forces", 4)
    stress = _read_last(text, "stresses", 8)
    count = mesh.points.shape[1]
    if (len(moved), len(reaction), len(stress)) != (count, count, 4 * len(mesh.tets)):
        raise RuntimeError("CalculiX results are incomplete")
    displacement = np.empty(mesh.points.shape)
    displacement[:, moved[:, 0].astype(int) - 1] = moved[:, 1:].T
    forces = np.empty(mesh.points.shape)
    forces[:, reaction[:, 0].astype(int) - 1] = reaction[:, 1:].T
    # Away from the supports, only the loads may act on the part
    loose = ~held.any(axis=0)
    if contact:
        loose &= ~contact(mesh.points)
    error = np.abs(forces - force.T)[:, loose].max()
    if error > 0.01 * np.abs(force.sum(axis=0)).max():
        raise RuntimeError(f"CalculiX gave a wrong answer: {error:.3g} N out of balance")
    xx, yy, zz, xy, xz, yz = stress[:, 2:].T
    von_mises = np.sqrt(
        ((xx - yy) ** 2 + (yy - zz) ** 2 + (zz - xx) ** 2) / 2
        + 3 * (xy**2 + xz**2 + yz**2)
    )
    # Four stress points of equal weight in each element
    total = np.bincount(stress[:, 0].astype(int) - 1, von_mises, len(mesh.tets))
    return Result(mesh, displacement, total / 4, forces)
