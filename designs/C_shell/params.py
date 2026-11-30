"""Named key dimensions of variant C (mm)."""
KEY = "C"
NAME = "Shell Rocker"
LABEL = "C SHELL"

SHELL_X, SHELL_Y, SHELL_R = 34.0, 16.0, 6.0   # closed leg section
SHELL_WALL = 2.2                              # ~5 perimeters
JOINER_LEN = 60.0
CLEARANCE_MODE = "rock"
ALPHA_DEG = 12.0
R_S = 250.0
FOOT_LEN = 164.0
FOOT_W = 70.0
R0 = 700.0
BAY = dict(x=58.0, z1=502.0)
HEAD = dict(x0=-46.0, x1=46.0, yh=48.0, z0=502.0, z1=692.0, perf_dz=62.0)
