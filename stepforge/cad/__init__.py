"""CAD engine: STEP in, plain data out.

This package is the only place that touches Open CASCADE. It knows nothing
about URDF, HTTP or the user interface and can be run on its own:

    python -m urdfit.cad.worker robot.step out_dir
"""
