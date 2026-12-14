"""Runs one converter tool under `python -I`: run_tool.py <tools/x.py> args...

-I leaves out the user's site packages, PYTHONPATH and the script's folder, so this puts tools/ (the tools import
each other) and build/pydeps (numpy / Pillow installed by the converter) on the path and runs the tool as __main__.
"""
import runpy
import sys
from pathlib import Path

script = Path(sys.argv[1]).resolve()
deps = script.parent.parent / "build" / "pydeps"
sys.path[:0] = [str(script.parent)] + ([str(deps)] if deps.is_dir() else [])
sys.argv = [str(script)] + sys.argv[2:]
runpy.run_path(str(script), run_name="__main__")
