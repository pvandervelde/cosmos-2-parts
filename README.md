# cosmos-2-parts

Parametric [build123d](https://github.com/gumyr/build123d) models of parts for
the Cooler Master Cosmos 2 case:

- **Radiator bracket** (`src/fan_bracket_cad/bracket.py`): two plates that hold a
  240 mm radiator (Alphacool NexXxoS ST30 X-Flow).
- **Pump bracket** (`src/pump_bracket_cad/bracket.py`): two plates that hold a pump
  and reservoir (Alphacool Eisbecher Aurora D5 250 mm) beside the motherboard
  tray, two bars that carry the pump clear of the radiator fans, and links that tie
  the plates to the radiator bracket.

The dimensions are at the top of each file. Check the ones marked `ASSUMED`
before printing.

## Setup

All tools run in a container, while your editor stays on the host. You need
[Podman](https://podman.io). There is nothing to install: `scripts/dev` builds
the image from `.devcontainer/Dockerfile` and runs a command inside it.

```bash
scripts/dev uv sync --locked --extra dev
```

## Build

```bash
scripts/dev uv run fan-bracket-build
scripts/dev uv run pump-bracket-build
scripts/dev uv run ruff check
```

Each build writes a STEP and a 3MF file for every part to `outputs/` and shows
the assembly in the OCP CAD Viewer, if it is running. The `pump_bracket_*_template`
files are 1 mm thick plates for checking the holes against the case.

## Tests and strength

```bash
scripts/dev uv run --extra dev --extra fea pytest
scripts/dev uv run python -m fan_bracket_cad.strength
scripts/dev uv run --extra fea python -m fan_bracket_cad.fea
scripts/dev uv run --extra fea python -m pump_bracket_cad.fea
```

`strength` does quick hand calculations. `fea` runs a finite element analysis of
both plates with [CalculiX](https://www.calculix.de), which is installed in the
container. All cases together take about 15 minutes. `--plate both` runs only
the assembled bracket, and `--case test` takes seconds. Both scripts use the
model's dimensions, and list their assumptions at the top of the file.

The pump bracket's `fea` covers the plates, bars and links, knocked in six
directions. Add `--case back` for one direction, or `--no-links` to leave the links
out. It exits with an error if a safety factor is too low. With `--save` it also
writes `outputs/fea/pump_bracket.html`, a 3D view of the bending, stresses and forces
to open in a browser, and a `.vtu` file for each direction for
[ParaView](https://www.paraview.org).

## VS Code (optional)

- To view models, install the **OCP CAD Viewer** extension
  (`bernhard-42.ocp-cad-viewer`) and open the viewer before building. Keep its
  version matching the `ocp-vscode` package in `uv.lock`.
- Run the `uv sync` command above, then choose `.venv/bin/python` with
  **Python: Select Interpreter**. The viewer and code completion both use it.
