"""Interactive 3D report of finite element results, as one HTML file.

It needs no internet connection and no other software than a browser.
"""

import base64
import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

TEMPLATE = Path(__file__).with_name("fea_report.html")


@dataclass
class Arrow:
    """A force on the part, drawn at a point."""

    name: str
    point: np.ndarray
    force: np.ndarray
    load: bool = False  # a load, rather than a support pushing back


@dataclass
class View:
    """One load case. All arrays are in the coordinates to show."""

    name: str
    note: str
    displacement: np.ndarray  # (3, n)
    stress: np.ndarray  # one value per element
    arrows: list[Arrow]
    results: dict[str, str] = field(default_factory=dict)


def _pack(values: np.ndarray, kind: str) -> str:
    return base64.b64encode(np.ascontiguousarray(values, kind).tobytes()).decode()


def _sharp_edges(points: np.ndarray, faces: np.ndarray) -> np.ndarray:
    """Edges between faces that meet at an angle: the outline of the part."""
    a, b, c = (points[:, faces[:, i]].T for i in range(3))
    normal = np.cross(b - a, c - a)
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
    edges = np.sort(faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2), axis=1)
    order = np.lexsort(edges.T)
    edges, owner = edges[order], order // 3
    pair = (edges[:-1] == edges[1:]).all(axis=1)
    bend = (normal[owner[:-1]] * normal[owner[1:]]).sum(axis=1) < 0.8
    return edges[:-1][pair & bend]


def write_report(
    path: Path,
    title: str,
    points: np.ndarray,
    tets: np.ndarray,
    faces: np.ndarray,
    views: list[View],
    limit: float,
) -> None:
    """Write the report. `faces` are the corners of the outer triangles, and `limit`
    is the stress where the required safety factor is just met.
    """
    used, index = np.unique(faces, return_inverse=True)
    index = index.reshape(-1, 3)
    corners = tets[:, :4]
    count = np.maximum(np.bincount(corners.ravel(), minlength=points.shape[1]), 1)
    cases = []
    for view in views:
        # Mean of the elements around each point, so the colours run smoothly
        total = np.bincount(
            corners.ravel(), np.repeat(view.stress, 4), minlength=points.shape[1]
        )
        cases.append(
            {
                "name": view.name,
                "note": view.note,
                "move": _pack(view.displacement[:, used].T, "<f4"),
                "stress": _pack((total / count)[used], "<f4"),
                "arrows": [
                    {
                        "name": a.name,
                        "at": np.round(a.point, 2).tolist(),
                        "force": np.round(a.force, 2).tolist(),
                        "load": a.load,
                    }
                    for a in view.arrows
                ],
                "results": view.results,
            }
        )
    data = {
        "title": title,
        "limit": limit,
        "points": _pack(points[:, used].T, "<f4"),
        "faces": _pack(index, "<u4"),
        "edges": _pack(_sharp_edges(points[:, used], index), "<u4"),
        "cases": cases,
    }
    text = json.dumps(data).replace("<", "\\u003c")
    path.write_text(TEMPLATE.read_text().replace("/*DATA*/null", text))
