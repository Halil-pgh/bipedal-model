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
R_S = 416.3               # sagittal sole radius: above the CoM height (pitch-stable), below the
                          # leg length (the hips can still pump the rocking). From the co-design
                          # runs sim.tune --codesign (docs/REAL_WORLD_PLAN.md): 377.7 without
                          # ballast (tune_real_v2.json), 416.3 with it (tune_real_ballast.json); was 250.
FOOT_LEN = 164.0
FOOT_W = 70.0
# Tread (docs/REAL_WORLD_PLAN.md, phase 2): TPU lattice + 0.5 mm silicone skin over the inner
# band of the sole, where the contact patch runs; the shoe skin is thinner (the tread takes the wear).
TREAD = 4.5
TREAD_W = 55.0
SHOE_SKIN = 1.6
# Ballast (docs/REAL_WORLD_PLAN.md, finding 7): steel in each shoe lowers the CoM, so the rocking
# chair's margin r_s - h grows (12 mm without) and a CoM error or a floor slope tilts the robot
# less. A ~0.6 mm steel sheet rolled to the sole, or steel shot in epoxy in the rib cells. Capped
# by the servo rule SF >= 2: ballast adds swing inertia, and 150 g gave SF 1.39 (~57 g is the limit).
BALLAST_G = 50.0
ROCKER_EXTRA = dict(tread=TREAD, tread_w=TREAD_W, skin=SHOE_SKIN, ballast_g=BALLAST_G)
R0 = 700.0                # initial frontal rocker radius
Y_IN0 = Lo.LEG_Y - 25.0

KEEL_Z_BOT = 232.0        # keel bottom (ground clearance in a 10 deg roll > 200 mm)
KEEL_HALF_W = 11.8
KEEL_X = 57.0
MAST_XC = -8.0            # mast centre (behind the IMU window)
HEAD = dict(x0=-40.0, x1=34.0, yh=40.0, z0=686.0, z1=744.0)
