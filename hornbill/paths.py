"""Project folders. Generated intermediates go to build/ (not tracked)."""
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build"              # meshes, parts.json, trajectory.csv
IMAGES = ROOT / "images"            # CAD views and analysis plots
RENDER = ROOT / "render"            # Blender stills and movie
CAD = ROOT / "cad"                  # FreeCAD model, STEP

MESHES = BUILD / "meshes"
PARTS_JSON = BUILD / "parts.json"
TRAJECTORY_CSV = BUILD / "trajectory.csv"
