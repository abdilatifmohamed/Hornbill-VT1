"""Hornbill VT-1: conceptual design and flight analysis of a quad-plane VTOL survey UAV.

Modules
    config     all design inputs (geometry, propulsion, battery, camera, mission)
    aero       wing and rotor aerodynamics (lift slope, drag polar, momentum theory)
    design     planform, stability, motor placement, mass budget, performance
    mission    point-mass simulation of a full survey mission
    hover      6-DOF hover dynamics with cascaded PID control and motor mixing
    report     text tables and plots

Command line:  python -m hornbill [design|mission|hover|all]
"""
from .config import CONFIG, Config
from .design import Design, size

__version__ = "2.0.0"
__all__ = ["CONFIG", "Config", "Design", "size", "__version__"]
