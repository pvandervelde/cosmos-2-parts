import os
import tempfile

from build123d import Compound, Lib3MF, Part, export_stl


def export_3mf(shape: Part | Compound, file_path: str) -> None:
    """Export a build123d shape to 3MF via an intermediate STL tessellation."""
    with tempfile.NamedTemporaryFile(suffix=".stl", delete=False) as f:
        stl_path = f.name
    try:
        export_stl(shape, stl_path)
        wrapper = Lib3MF.Wrapper()
        model = wrapper.CreateModel()
        model.QueryReader("stl").ReadFromFile(stl_path)
        model.QueryWriter("3mf").WriteToFile(file_path)
    finally:
        os.unlink(stl_path)
