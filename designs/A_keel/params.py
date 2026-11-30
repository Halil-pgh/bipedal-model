"""Named key dimensions of variant A (mm). The rocker values are the starting
point; build.py re-tunes R / foot lateral span from the CAD mass properties
(analysis.lateral.design_rocker) and stores them in out/A/tuned.json."""
from designs.shared import layout as Lo

KEY = "A"
NAME = "Keel Rocker"
LABEL = "A KEEL"

TUBE_OD = 16.0            # Al 6063 round tube 16 x 1 (UNVERIFIED stock)
SOCKET_WALL = 4.0
CLEARANCE_MODE = "rock"   # clearance from lateral rocking
ALPHA_DEG = 12.0          # nominal step half-angle
R_S = 250.0               # sagittal sole radius
FOOT_LEN = 164.0
FOOT_W = 70.0
R0 = 700.0                # initial frontal rocker radius
Y_IN0 = Lo.LEG_Y - 25.0

KEEL_Z_BOT = 232.0        # keel bottom (ground clearance in a 10 deg roll > 200 mm)
KEEL_HALF_W = 11.8
KEEL_X = 57.0
MAST_XC = -8.0            # mast centre (behind the IMU window)
HEAD = dict(x0=-40.0, x1=34.0, yh=40.0, z0=686.0, z1=744.0)
